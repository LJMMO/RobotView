#include "ui/osg/RobotOsgModelInfo.h"

QString robotOsgModelKindLabel(RobotOsgModelKind kind)
{
    switch (kind)
    {
    case RobotOsgModelKind::PointCloud:
        return QStringLiteral("点云");
    case RobotOsgModelKind::CadMesh:
        return QStringLiteral("CAD 网格");
    case RobotOsgModelKind::PoseWaypoint:
        return QStringLiteral("位姿点位");
    case RobotOsgModelKind::Unknown:
    default:
        return QStringLiteral("未知");
    }
}
