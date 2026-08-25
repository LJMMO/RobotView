#include "planning/RobotTpStrategyProcessCatalog.h"

#include "planning/RobotTpStrategyParamSchema.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegExp>
#include <QTextStream>

namespace
{
RobotTpStrategyOperationType guessOperationType(const QString& strategyName)
{
    const QString lower = strategyName.toLower();
    if (lower.contains(QStringLiteral("离散")) || lower.contains(QStringLiteral("discretizer")))
    {
        return RobotTpStrategyOperationType::Discrete;
    }
    if (lower.contains(QStringLiteral("预览")) || lower.contains(QStringLiteral("预显示")) ||
        lower.contains(QStringLiteral("preview")))
    {
        return RobotTpStrategyOperationType::PreDisplay;
    }
    if (lower.contains(QStringLiteral("创建")) || lower.contains(QStringLiteral("creator")) ||
        lower.contains(QStringLiteral("指令")))
    {
        return RobotTpStrategyOperationType::Create;
    }
    if (!strategyName.isEmpty())
    {
        return RobotTpStrategyOperationType::Processing;
    }
    return RobotTpStrategyOperationType::Unknown;
}

QStringList parseCsvLine(const QString& line)
{
    return line.split(',', Qt::KeepEmptyParts);
}

QString escapeCsvField(const QString& value)
{
    if (!value.contains(',') && !value.contains('"') && !value.contains('\n'))
    {
        return value;
    }
    QString escaped = value;
    escaped.replace(QLatin1Char('"'), QStringLiteral("\"\""));
    return QStringLiteral("\"%1\"").arg(escaped);
}
} // namespace

QString RobotTpStrategyProcessCatalog::defaultResourceRoot()
{
    const QString appDir = QCoreApplication::applicationDirPath();
    return QDir::cleanPath(QDir(appDir).filePath(QStringLiteral("../resource/轨迹策略")));
}

QString RobotTpStrategyProcessCatalog::processFlowDirectory(const QString& resourceRoot)
{
    return QDir(resourceRoot).filePath(QStringLiteral("ProcessFlow"));
}

RobotTpStrategyProcessCatalog::RobotTpStrategyProcessCatalog(const QString& resourceRoot)
    : resourceRoot_(resourceRoot)
{
}

bool RobotTpStrategyProcessCatalog::reload(QString* errorMessage)
{
    entries_.clear();
    const QDir flowDir(processFlowDirectory(resourceRoot_));
    if (!flowDir.exists())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未找到 ProcessFlow 目录: %1").arg(flowDir.absolutePath());
        }
        return false;
    }

    const QFileInfoList files = flowDir.entryInfoList({QStringLiteral("*.csv")}, QDir::Files);
    for (const QFileInfo& fileInfo : files)
    {
        ProcessEntry entry;
        entry.id = fileInfo.completeBaseName();
        entry.displayName = fileInfo.completeBaseName();
        entry.flowPath = fileInfo.absoluteFilePath();
        entries_.push_back(entry);
    }

    if (entries_.isEmpty() && errorMessage)
    {
        *errorMessage = QStringLiteral("ProcessFlow 目录为空: %1").arg(flowDir.absolutePath());
        return false;
    }
    return true;
}

RobotTpStrategyProcessRecipe RobotTpStrategyProcessCatalog::parseRecipeFile(
    const QString& filePath,
    const QString& fallbackProcessName,
    QString* errorMessage) const
{
    RobotTpStrategyProcessRecipe recipe;
    recipe.sourcePath = filePath;
    recipe.processName = fallbackProcessName;

    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("无法打开工艺文件: %1").arg(filePath);
        }
        return {};
    }

    const QString content = QString::fromUtf8(file.readAll());
    const QStringList lines = content.split(QRegExp(QStringLiteral("[\r\n]+")), QString::SkipEmptyParts);
    if (lines.isEmpty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("工艺 CSV 为空: %1").arg(filePath);
        }
        return {};
    }

    const QStringList cells = parseCsvLine(lines.first());
    if (cells.size() < 2)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("工艺 CSV 格式无效: %1").arg(filePath);
        }
        return {};
    }

    recipe.processName = cells.first().trimmed();
    if (recipe.processName.isEmpty())
    {
        recipe.processName = fallbackProcessName;
    }

    int nodeIndex = 0;
    for (int cellIndex = 1; cellIndex < cells.size(); ++cellIndex)
    {
        const QString displayName = cells.at(cellIndex).trimmed();
        if (displayName.isEmpty())
        {
            continue;
        }

        RobotTpStrategyNodeSummary node;
        node.index = nodeIndex++;
        node.displayName = displayName;
        node.name = displayName;
        node.operationType = guessOperationType(displayName);

        RobotTpStrategyParamSchema schema;
        if (schema.loadFromDisplayName(resourceRoot_, displayName))
        {
            node.params = schema.defaultParams();
        }
        recipe.nodes.push_back(node);
    }

    for (int lineIndex = 1; lineIndex < lines.size(); ++lineIndex)
    {
        const QStringList paramCells = parseCsvLine(lines.at(lineIndex));
        if (paramCells.size() < 3)
        {
            continue;
        }
        if (paramCells.at(0).trimmed().compare(QStringLiteral("PARAM"), Qt::CaseInsensitive) != 0)
        {
            continue;
        }

        const QString displayName = paramCells.at(1).trimmed();
        QString jsonText = paramCells.at(2).trimmed();
        for (int extra = 3; extra < paramCells.size(); ++extra)
        {
            jsonText += QLatin1Char(',') + paramCells.at(extra);
        }
        if (jsonText.startsWith(QLatin1Char('"')) && jsonText.endsWith(QLatin1Char('"')))
        {
            jsonText = jsonText.mid(1, jsonText.size() - 2);
            jsonText.replace(QStringLiteral("\"\""), QStringLiteral("\""));
        }

        const QJsonDocument document = QJsonDocument::fromJson(jsonText.toUtf8());
        if (!document.isObject())
        {
            continue;
        }

        for (RobotTpStrategyNodeSummary& node : recipe.nodes)
        {
            if (node.displayName == displayName)
            {
                node.params = document.object();
                break;
            }
        }
    }

    recipe.valid = !recipe.nodes.empty();
    if (!recipe.valid && errorMessage)
    {
        *errorMessage = QStringLiteral("工艺未包含策略节点: %1").arg(filePath);
    }
    return recipe;
}

RobotTpStrategyProcessRecipe RobotTpStrategyProcessCatalog::loadRecipe(
    const QString& processId,
    QString* errorMessage) const
{
    for (const ProcessEntry& entry : entries_)
    {
        if (entry.id == processId)
        {
            return parseRecipeFile(entry.flowPath, entry.displayName, errorMessage);
        }
    }

    if (errorMessage)
    {
        *errorMessage = QStringLiteral("未知工艺: %1").arg(processId);
    }
    return {};
}

RobotTpStrategyProcessRecipe RobotTpStrategyProcessCatalog::loadRecipeFromFile(
    const QString& filePath,
    QString* errorMessage) const
{
    const QFileInfo info(filePath);
    return parseRecipeFile(filePath, info.completeBaseName(), errorMessage);
}

bool RobotTpStrategyProcessCatalog::saveRecipe(
    const RobotTpStrategyProcessRecipe& recipe,
    const QString& filePath,
    QString* errorMessage) const
{
    if (!recipe.valid || recipe.nodes.empty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("工艺配方无效，无法保存");
        }
        return false;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("无法写入工艺文件: %1").arg(filePath);
        }
        return false;
    }

    QTextStream stream(&file);
    stream.setCodec("UTF-8");

    QStringList header;
    header << (recipe.processName.isEmpty() ? QFileInfo(filePath).completeBaseName() : recipe.processName);
    for (const RobotTpStrategyNodeSummary& node : recipe.nodes)
    {
        header << node.displayName;
    }
    stream << header.join(QLatin1Char(',')) << QLatin1Char('\n');

    for (const RobotTpStrategyNodeSummary& node : recipe.nodes)
    {
        if (node.params.isEmpty())
        {
            continue;
        }
        const QByteArray json = QJsonDocument(node.params).toJson(QJsonDocument::Compact);
        stream << QStringLiteral("PARAM,")
               << escapeCsvField(node.displayName) << QLatin1Char(',')
               << escapeCsvField(QString::fromUtf8(json)) << QLatin1Char('\n');
    }

    return true;
}
