#ifndef _ROBOTVIEW_OSG_MODEL_INFO_H_
#define _ROBOTVIEW_OSG_MODEL_INFO_H_
#include "RobotExport.h"

#include <QString>

#include <QColor>
#include <QMetaType>

enum class RobotOsgModelKind
{
    Unknown = 0,
    PointCloud,
    CadMesh,
    PoseWaypoint
};

struct ROBOTMODELVIEWER_API RobotOsgModelInfo
{
    QString id;
    QString name;
    QString sourcePath;
    RobotOsgModelKind kind = RobotOsgModelKind::Unknown;

    double positionX = 0.0;
    double positionY = 0.0;
    double positionZ = 0.0;

    double rotationX = 0.0;
    double rotationY = 0.0;
    double rotationZ = 0.0;

    double boundsMinX = 0.0;
    double boundsMinY = 0.0;
    double boundsMinZ = 0.0;
    double boundsMaxX = 0.0;
    double boundsMaxY = 0.0;
    double boundsMaxZ = 0.0;

    int vertexCount = -1;
    int triangleCount = -1;

    bool hasEditableSolid = false;

    bool isValid() const
    {
        return !id.isEmpty();
    }

    static RobotOsgModelInfo empty()
    {
        return RobotOsgModelInfo();
    }
};

struct ROBOTMODELVIEWER_API RobotOsgModelLoadOptions
{
    QString modelId;
    QString displayName;
    QString sourcePath;
    RobotOsgModelKind kind = RobotOsgModelKind::Unknown;
    int vertexCount = -1;
    int triangleCount = -1;
    bool hasEditableSolid = false;
    bool hasInitialPosition = false;
    double initialPositionX = 0.0;
    double initialPositionY = 0.0;
    double initialPositionZ = 0.0;
    bool hasInitialRotation = false;
    double initialRotationX = 0.0;
    double initialRotationY = 0.0;
    double initialRotationZ = 0.0;
    // 机械臂等已带正确空间布局的节点不应再被 wrapSceneModelNode 居中偏移。
    bool skipContentCentering = false;
    // 连续添加点位时避免每次自动全览打断操作。
    bool skipAutoFrame = false;
};

QString ROBOTMODELVIEWER_API robotOsgModelKindLabel(RobotOsgModelKind kind);

inline QColor robotOsgDefaultModelColor()
{
    return QColor(46, 184, 72);
}

Q_DECLARE_METATYPE(RobotOsgModelInfo)

#endif // _ROBOTVIEW_OSG_MODEL_INFO_H_
