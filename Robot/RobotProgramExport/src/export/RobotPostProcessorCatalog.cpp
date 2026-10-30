#include "export/RobotPostProcessorCatalog.h"

#include "app/RobotAppPaths.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>

namespace
{
QString readTextSnippet(const QString& filePath, int maxChars = 8192)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        return QString();
    }
    return QString::fromUtf8(file.read(maxChars));
}

QStringList parseBrandKeywords(const QJsonObject& object)
{
    QStringList keywords;
    for (const QJsonValue& value : object.value(QStringLiteral("brands")).toArray())
    {
        const QString brand = value.toString().trimmed().toLower();
        if (!brand.isEmpty())
        {
            keywords.push_back(brand);
        }
    }
    return keywords;
}

QStringList brandKeywordsFromId(const QString& id)
{
    const int separator = id.indexOf(QLatin1Char('_'));
    if (separator > 0)
    {
        return {id.left(separator).toLower()};
    }
    return {};
}

RobotPostProcessorInfo infoFromRegistryObject(const QJsonObject& object)
{
    RobotPostProcessorInfo info;
    info.id = object.value(QStringLiteral("id")).toString();
    info.displayName = object.value(QStringLiteral("displayName")).toString(info.id);
    info.programExtension = object.value(QStringLiteral("extension")).toString(QStringLiteral("txt"));
    info.moduleName = object.value(QStringLiteral("module")).toString();
    info.className = object.value(QStringLiteral("class")).toString(QStringLiteral("RobotPost"));
    info.defaultAxes = object.value(QStringLiteral("defaultAxes")).toInt(6);
    info.fileName = object.value(QStringLiteral("file")).toString();
    info.brandKeywords = parseBrandKeywords(object);
    return info;
}

bool loadFromRegistryJson(const QString& registryPath, QVector<RobotPostProcessorInfo>* outEntries)
{
    QFile file(registryPath);
    if (!file.open(QIODevice::ReadOnly))
    {
        return false;
    }

    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    if (!document.isObject())
    {
        return false;
    }

    const QJsonArray postprocessors = document.object().value(QStringLiteral("postprocessors")).toArray();
    if (postprocessors.isEmpty())
    {
        return false;
    }

    outEntries->clear();
    for (const QJsonValue& value : postprocessors)
    {
        const RobotPostProcessorInfo info = infoFromRegistryObject(value.toObject());
        if (!info.id.isEmpty())
        {
            outEntries->push_back(info);
        }
    }
    return !outEntries->isEmpty();
}
} // namespace

RobotPostProcessorCatalog::RobotPostProcessorCatalog(const QString& postsDirectory)
    : postsDirectory_(postsDirectory.isEmpty() ? RobotPostProcessorCatalog::postsDirectory() : postsDirectory)
{
}

QString RobotPostProcessorCatalog::postsDirectory()
{
    return RobotAppPaths::postProcessorsResourceDir();
}

bool RobotPostProcessorCatalog::refresh(QString* errorMessage)
{
    entries_.clear();

    const QString registryPath =
        QDir(RobotAppPaths::programExportResourceDir()).filePath(QStringLiteral("postprocessor_map.json"));
    if (loadFromRegistryJson(registryPath, &entries_))
    {
        return true;
    }

    QDir dir(postsDirectory_);
    if (!dir.exists())
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"后处理器目录不存在：%1").arg(postsDirectory_);
        }
        return false;
    }

    const QStringList files = dir.entryList(
        QStringList() << QStringLiteral("*.py"),
        QDir::Files,
        QDir::Name);
    for (const QString& fileName : files)
    {
        if (fileName == QStringLiteral("robodk.py"))
        {
            continue;
        }

        const QString filePath = dir.absoluteFilePath(fileName);
        const QString snippet = readTextSnippet(filePath);
        if (!snippet.contains(QStringLiteral("class RobotPost")))
        {
            continue;
        }

        RobotPostProcessorInfo info;
        info.fileName = fileName;
        info.id = QFileInfo(fileName).completeBaseName();
        info.displayName = info.id;
        info.moduleName = info.id;
        info.brandKeywords = brandKeywordsFromId(info.id);
        info.programExtension = readProgramExtension(filePath);
        entries_.push_back(info);
    }

    if (entries_.isEmpty() && errorMessage)
    {
        *errorMessage = QString::fromUtf8(u8"未找到可用的后处理器配置或脚本。");
        return false;
    }

    return true;
}

RobotPostProcessorInfo RobotPostProcessorCatalog::findById(const QString& id) const
{
    for (const RobotPostProcessorInfo& info : entries_)
    {
        if (info.id == id)
        {
            return info;
        }
    }
    return RobotPostProcessorInfo{};
}

QString RobotPostProcessorCatalog::defaultPostProcessorIdForArmName(const QString& armName) const
{
    const QString lower = armName.toLower();

    const RobotPostProcessorInfo* bestMatch = nullptr;
    int bestKeywordLength = 0;
    for (const RobotPostProcessorInfo& info : entries_)
    {
        for (const QString& keyword : info.brandKeywords)
        {
            if (keyword.isEmpty() || !lower.contains(keyword))
            {
                continue;
            }
            if (keyword.size() > bestKeywordLength)
            {
                bestKeywordLength = keyword.size();
                bestMatch = &info;
            }
        }
    }

    if (bestMatch)
    {
        return bestMatch->id;
    }

    return entries_.isEmpty() ? QString() : entries_.first().id;
}

QString RobotPostProcessorCatalog::readProgramExtension(const QString& filePath)
{
    const QString snippet = readTextSnippet(filePath);
    static const QRegularExpression pattern(
        QStringLiteral(R"(PROG_EXT\s*=\s*['\"]([^'\"]+)['\"])"));
    const QRegularExpressionMatch match = pattern.match(snippet);
    if (match.hasMatch())
    {
        return match.captured(1);
    }
    return QStringLiteral("txt");
}
