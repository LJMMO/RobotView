#ifndef _ROBOTKINEMATICS_ROBOT_PACKAGE_CATALOG_H_
#define _ROBOTKINEMATICS_ROBOT_PACKAGE_CATALOG_H_
#include "RobotExport.h"

#include <QString>
#include <vector>

struct ROBOTKINEMATICS_API RobotPackageCatalogEntry
{
    QString groupName;
    QString modelName;
    QString packageDir;
    QString urdfPath;
    QString thumbnailPath;
};

struct ROBOTKINEMATICS_API RobotPackageCatalogGroup
{
    QString name;
    std::vector<RobotPackageCatalogEntry> entries;
};

class ROBOTKINEMATICS_API RobotRobotPackageCatalog
{
public:
    static std::vector<RobotPackageCatalogGroup> scan(const QString& robotsRootDir);
};

#endif // _ROBOTKINEMATICS_ROBOT_PACKAGE_CATALOG_H_
