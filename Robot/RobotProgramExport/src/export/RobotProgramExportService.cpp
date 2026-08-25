#include "export/RobotProgramExportService.h"

#include "app/RobotAppPaths.h"
#include "export/RobotProgramExportConverter.h"
#include "export/RobotProgramExportJobJson.h"
#include "export/RobotProgramExportValidator.h"
#include "export/RobotPostProcessorCatalog.h"
#include "export/RobotPythonProcessRunner.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>
#include <QUuid>

RobotProgramExportService::RobotProgramExportService() = default;

QStringList RobotProgramExportService::validate(const RobotProgramExportRequest& request) const
{
    RobotProgramExportValidator validator;
    return validator.validate(request);
}

bool RobotProgramExportService::writeJobJson(
    const RobotExportJob& job,
    const QString& filePath,
    QString* errorMessage) const
{
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"无法写入导出任务文件：%1").arg(filePath);
        }
        return false;
    }

    const QJsonDocument document(robotProgramExportJobToJson(job));
    file.write(document.toJson(QJsonDocument::Indented));
    return true;
}

bool RobotProgramExportService::collectManifestFiles(
    const QString& manifestPath,
    QStringList* outputFiles,
    QString* errorMessage) const
{
    QFile file(manifestPath);
    if (!file.open(QIODevice::ReadOnly))
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"无法读取导出结果清单：%1").arg(manifestPath);
        }
        return false;
    }

    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    if (!document.isObject())
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"导出结果清单格式无效。");
        }
        return false;
    }

    const QJsonArray files = document.object().value(QStringLiteral("files")).toArray();
    if (outputFiles)
    {
        outputFiles->clear();
        for (const QJsonValue& value : files)
        {
            outputFiles->append(value.toString());
        }
    }
    return true;
}

RobotProgramExportResult RobotProgramExportService::exportProgram(const RobotProgramExportRequest& request) const
{
    RobotProgramExportResult result;
    const QStringList issues = validate(request);
    if (!issues.isEmpty())
    {
        result.errorMessage = issues.join(QLatin1Char('\n'));
        return result;
    }

    RobotPostProcessorCatalog catalog(
        request.options.postsDirectory.isEmpty() ? RobotPostProcessorCatalog::postsDirectory()
                                                 : request.options.postsDirectory);
    QString catalogError;
    if (!catalog.refresh(&catalogError))
    {
        result.errorMessage = catalogError;
        return result;
    }

    RobotExportJob job;
    QStringList warnings;
    RobotProgramExportConverter converter;
    if (!converter.convert(request, catalog, &job, &warnings, &result.errorMessage))
    {
        return result;
    }

    if (!job.programs.isEmpty() && job.programs.first().instructions.isEmpty())
    {
        result.errorMessage = QString::fromUtf8(u8"没有可导出的运动指令。");
        return result;
    }

    if (!job.programs.isEmpty())
    {
        RobotExportInstruction header;
        header.op = QStringLiteral("RunMessage");
        header.text = QStringLiteral("Program exported from Robot");
        header.comment = true;
        job.programs[0].instructions.prepend(header);
    }

    QTemporaryDir tempDir;
    if (!tempDir.isValid())
    {
        result.errorMessage = QString::fromUtf8(u8"无法创建临时导出目录。");
        return result;
    }

    const QString jobPath = tempDir.filePath(QStringLiteral("export_job.json"));
    if (!writeJobJson(job, jobPath, &result.errorMessage))
    {
        return result;
    }
    result.generatedJobPath = jobPath;

    const QString manifestPath = RobotAppPaths::programExportManifestPath();
    {
        QDir exportTempDir(RobotAppPaths::programExportTempDir());
        if (!exportTempDir.exists() && !QDir().mkpath(exportTempDir.path()))
        {
            result.errorMessage =
                QString::fromUtf8(u8"无法创建导出临时目录：%1").arg(exportTempDir.path());
            return result;
        }
    }

    const QString runnerScript = request.options.runnerScriptPath.isEmpty()
        ? RobotAppPaths::programExportRunnerScriptPath()
        : request.options.runnerScriptPath;

    RobotPythonProcessRunner runner;
    RobotPythonProcessRunner::RunOptions runOptions;
    runOptions.pythonExecutable = request.options.pythonExecutable;
    runOptions.scriptPath = runnerScript;
    runOptions.workingDirectory = request.outputDirectory;
    runOptions.arguments = QStringList()
        << QStringLiteral("--job") << jobPath << QStringLiteral("--output") << request.outputDirectory
        << QStringLiteral("--manifest") << manifestPath;

    const RobotPythonProcessRunner::RunResult runResult = runner.run(runOptions);
    result.logText = runResult.stdOut;
    if (!runResult.stdErr.isEmpty())
    {
        result.logText += (result.logText.isEmpty() ? QString() : QStringLiteral("\n")) + runResult.stdErr;
    }
    if (!warnings.isEmpty())
    {
        result.logText = warnings.join(QLatin1Char('\n')) +
            (result.logText.isEmpty() ? QString() : QStringLiteral("\n")) + result.logText;
    }

    const auto cleanupManifest = [&manifestPath]() {
        QFile::remove(manifestPath);
    };

    if (runResult.timedOut || runResult.exitCode != 0)
    {
        cleanupManifest();
        result.errorMessage = runResult.timedOut ? QString::fromUtf8(u8"Python 导出超时。")
                                                 : QString::fromUtf8(u8"Python 导出失败，退出码 %1").arg(runResult.exitCode);
        if (!runResult.stdErr.isEmpty())
        {
            result.errorMessage += QStringLiteral("\n") + runResult.stdErr;
        }
        return result;
    }

    if (!collectManifestFiles(manifestPath, &result.outputFiles, &result.errorMessage))
    {
        cleanupManifest();
        return result;
    }

    cleanupManifest();

    result.success = !result.outputFiles.isEmpty();
    if (!result.success)
    {
        result.errorMessage = QString::fromUtf8(u8"导出完成，但未生成任何控制器程序文件。");
    }
    return result;
}
