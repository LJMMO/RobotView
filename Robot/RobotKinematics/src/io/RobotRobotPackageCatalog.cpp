#include "io/RobotRobotPackageCatalog.h"

#include <QDir>
#include <QFileInfo>

namespace
{
    bool isRobotPackageDir(const QDir& modelDir)
    {
        return QDir(modelDir.filePath(QStringLiteral("urdf"))).exists() &&
            QDir(modelDir.filePath(QStringLiteral("meshes"))).exists();
    }

    QString findUrdfInPackage(const QDir& modelDir)
    {
        const QDir urdfDir(modelDir.filePath(QStringLiteral("urdf")));
        if (!urdfDir.exists())
        {
            return {};
        }

        const QString modelName = modelDir.dirName();
        const QString preferred = urdfDir.filePath(modelName + QStringLiteral(".urdf"));
        if (QFileInfo::exists(preferred))
        {
            return QDir::cleanPath(preferred);
        }

        const QStringList urdfFiles = urdfDir.entryList(
            QStringList() << QStringLiteral("*.urdf"),
            QDir::Files,
            QDir::Name);
        if (urdfFiles.isEmpty())
        {
            return {};
        }

        return QDir::cleanPath(urdfDir.filePath(urdfFiles.first()));
    }

    QString findThumbnailInPackage(const QDir& modelDir)
    {
        const QString modelName = modelDir.dirName();
        const QString preferred = modelDir.filePath(modelName + QStringLiteral(".png"));
        if (QFileInfo::exists(preferred))
        {
            return QDir::cleanPath(preferred);
        }

        const QStringList pngFiles = modelDir.entryList(
            QStringList() << QStringLiteral("*.png") << QStringLiteral("*.PNG"),
            QDir::Files,
            QDir::Name);
        for (const QString& fileName : pngFiles)
        {
            const QString filePath = QDir::cleanPath(modelDir.filePath(fileName));
            if (QFileInfo::exists(filePath))
            {
                return filePath;
            }
        }

        return {};
    }

    RobotPackageCatalogEntry makeEntry(const QString& groupName, const QDir& modelDir)
    {
        RobotPackageCatalogEntry entry;
        entry.groupName = groupName;
        entry.modelName = modelDir.dirName();
        entry.packageDir = QDir::cleanPath(modelDir.absolutePath());
        entry.urdfPath = findUrdfInPackage(modelDir);
        entry.thumbnailPath = findThumbnailInPackage(modelDir);
        return entry;
    }

}

std::vector<RobotPackageCatalogGroup> RobotRobotPackageCatalog::scan(const QString& robotsRootDir)
{
    std::vector<RobotPackageCatalogGroup> groups;

    const QDir robotsRoot(robotsRootDir);
    if (!robotsRoot.exists())
    {
        return groups;
    }

    const QStringList groupNames = robotsRoot.entryList(
        QDir::Dirs | QDir::NoDotAndDotDot,
        QDir::Name);

    for (const QString& groupName : groupNames)
    {
        const QDir groupDir(robotsRoot.filePath(groupName));
        const QStringList modelNames = groupDir.entryList(
            QDir::Dirs | QDir::NoDotAndDotDot,
            QDir::Name);
        if (modelNames.isEmpty())
        {
            continue;
        }

        RobotPackageCatalogGroup group;
        group.name = groupName;

        for (const QString& modelName : modelNames)
        {
            const QDir modelDir(groupDir.filePath(modelName));
            if (!isRobotPackageDir(modelDir))
            {
                continue;
            }

            RobotPackageCatalogEntry entry = makeEntry(groupName, modelDir);
            if (entry.urdfPath.isEmpty())
            {
                continue;
            }
            group.entries.push_back(std::move(entry));
        }

        if (!group.entries.empty())
        {
            groups.push_back(std::move(group));
        }
    }

    return groups;
}
