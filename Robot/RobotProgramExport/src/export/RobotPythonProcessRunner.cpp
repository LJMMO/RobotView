#include "export/RobotPythonProcessRunner.h"

#include "app/RobotAppPaths.h"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QProcess>
#include <QProcessEnvironment>
#include <QStandardPaths>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace
{
QString findPythonOnPath()
{
    const QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
    const QString pathValue = env.value(QStringLiteral("PATH"));
#if defined(Q_OS_WIN)
    const QChar separator = QLatin1Char(';');
#else
    const QChar separator = QLatin1Char(':');
#endif
    for (const QString& entry : pathValue.split(separator, Qt::SkipEmptyParts))
    {
        const QString candidate = QDir(entry).filePath(QStringLiteral("python.exe"));
        if (QFileInfo::exists(candidate))
        {
            return QDir::cleanPath(candidate);
        }
    }
    return QString();
}

QString findWindowsPythonFromRegistry()
{
#ifdef Q_OS_WIN
    HKEY key = nullptr;
    if (RegOpenKeyExW(
            HKEY_LOCAL_MACHINE,
            L"SOFTWARE\\Python\\PythonCore",
            0,
            KEY_READ,
            &key) != ERROR_SUCCESS)
    {
        return QString();
    }

    DWORD index = 0;
    wchar_t versionName[256];
    DWORD versionNameSize = 256;
    QString bestPath;
    while (RegEnumKeyExW(key, index, versionName, &versionNameSize, nullptr, nullptr, nullptr, nullptr) ==
           ERROR_SUCCESS)
    {
        HKEY versionKey = nullptr;
        if (RegOpenKeyExW(key, versionName, 0, KEY_READ, &versionKey) == ERROR_SUCCESS)
        {
            HKEY installKey = nullptr;
            if (RegOpenKeyExW(
                    versionKey,
                    L"InstallPath",
                    0,
                    KEY_READ,
                    &installKey) == ERROR_SUCCESS)
            {
                wchar_t installPath[512];
                DWORD installPathSize = sizeof(installPath);
                DWORD type = REG_SZ;
                if (RegQueryValueExW(
                        installKey,
                        nullptr,
                        nullptr,
                        &type,
                        reinterpret_cast<LPBYTE>(installPath),
                        &installPathSize) == ERROR_SUCCESS)
                {
                    const QString candidate =
                        QDir(QString::fromWCharArray(installPath)).filePath(QStringLiteral("python.exe"));
                    if (QFileInfo::exists(candidate))
                    {
                        bestPath = QDir::cleanPath(candidate);
                    }
                }
                RegCloseKey(installKey);
            }
            RegCloseKey(versionKey);
        }
        ++index;
        versionNameSize = 256;
    }
    RegCloseKey(key);
    return bestPath;
#else
    return QString();
#endif
}
} // namespace

QString RobotPythonProcessRunner::resolvePythonExecutable(const QString& configuredPath)
{
    if (!configuredPath.isEmpty() && QFileInfo::exists(configuredPath))
    {
        return QDir::cleanPath(configuredPath);
    }

    const QString bundledPython = RobotAppPaths::bundledPythonExecutablePath();
    if (QFileInfo::exists(bundledPython))
    {
        return QDir::cleanPath(bundledPython);
    }

    const QString fromPath = findPythonOnPath();
    if (!fromPath.isEmpty())
    {
        return fromPath;
    }

    const QString fromRegistry = findWindowsPythonFromRegistry();
    if (!fromRegistry.isEmpty())
    {
        return fromRegistry;
    }

    const QStringList commonCandidates = {
        QStringLiteral("C:/Python312/python.exe"),
        QStringLiteral("C:/Python311/python.exe"),
        QStringLiteral("C:/Python310/python.exe"),
        QStringLiteral("C:/Program Files/RoboDK/Python37/python.exe"),
    };
    for (const QString& candidate : commonCandidates)
    {
        if (QFileInfo::exists(candidate))
        {
            return QDir::cleanPath(candidate);
        }
    }

    return QString();
}

RobotPythonProcessRunner::RunResult RobotPythonProcessRunner::run(const RunOptions& options) const
{
    RunResult result;
    if (options.scriptPath.isEmpty())
    {
        result.stdErr = QString::fromUtf8(u8"未指定 Python 脚本。");
        return result;
    }

    const QString pythonExecutable = resolvePythonExecutable(options.pythonExecutable);
    if (pythonExecutable.isEmpty())
    {
        result.stdErr = QString::fromUtf8(u8"未找到 Python 解释器。");
        return result;
    }

    QProcess process;
    process.setProgram(pythonExecutable);
    process.setArguments(QStringList() << options.scriptPath << options.arguments);
    if (!options.workingDirectory.isEmpty())
    {
        process.setWorkingDirectory(options.workingDirectory);
    }

    process.start();
    if (!process.waitForStarted(10000))
    {
        result.stdErr = process.errorString();
        return result;
    }

    const int timeoutMs = options.timeoutMs > 0 ? options.timeoutMs : 120000;
    if (!process.waitForFinished(timeoutMs))
    {
        process.kill();
        process.waitForFinished(3000);
        result.timedOut = true;
        result.stdErr = QString::fromUtf8(u8"Python 导出进程超时。");
        result.stdOut = QString::fromUtf8(process.readAllStandardOutput());
        result.exitCode = -1;
        return result;
    }

    result.exitCode = process.exitCode();
    result.stdOut = QString::fromUtf8(process.readAllStandardOutput());
    result.stdErr = QString::fromUtf8(process.readAllStandardError());
    return result;
}
