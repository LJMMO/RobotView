#ifndef _ROBOTBACKEND_DATA_OBJECT_H_
#define _ROBOTBACKEND_DATA_OBJECT_H_
#include "RobotExport.h"

#include <QString>
#include <QVariantMap>

enum class RobotDataSide
{
    Frontend = 0,
    Backend
};

enum class RobotDataKind
{
    Root = 0,
    Branch,
    Page,
    Dock,
    View,
    Panel,
    Manager,
    Settings,
    Session,
    Collection,
    Sample,
    SceneObject,
    PointCloud,
    CadModel,
    Device,
    RobotArm,
    RobotProgram,
    TrajectoryPoint,
    RuntimeObject
};

struct ROBOTBACKEND_API RobotDataObject
{
    QString id;
    QString name;
    RobotDataSide side = RobotDataSide::Backend;
    RobotDataKind kind = RobotDataKind::RuntimeObject;
    QString parentId;
    QString sourcePath;
    QVariantMap metadata;

    bool isValid() const
    {
        return !id.isEmpty();
    }
};

QString ROBOTBACKEND_API robotDataSideLabel(RobotDataSide side);
QString ROBOTBACKEND_API robotDataKindLabel(RobotDataKind kind);
QString ROBOTBACKEND_API robotDataObjectDisplaySummary(const RobotDataObject& object);

namespace RobotDataMetadataKey
{
inline QString order() { return QStringLiteral("order"); }
inline QString allowsClearChildren() { return QStringLiteral("allowsClearChildren"); }
inline QString dockVisible() { return QStringLiteral("dockVisible"); }
inline QString dockPinned() { return QStringLiteral("dockPinned"); }
inline QString dockWidgetObjectName() { return QStringLiteral("dockWidgetObjectName"); }
inline QString sceneVisible() { return QStringLiteral("sceneVisible"); }
inline QString quadraticSurface() { return QStringLiteral("quadraticSurface"); }
}

#endif // _ROBOTBACKEND_DATA_OBJECT_H_
