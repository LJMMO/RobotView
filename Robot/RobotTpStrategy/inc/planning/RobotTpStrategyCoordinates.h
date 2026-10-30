#ifndef _ROBOTTPSTRATEGY_COORDINATES_H_
#define _ROBOTTPSTRATEGY_COORDINATES_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "model/RobotSceneModel.h"

#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

class ROBOTTPSTRATEGY_API RobotTpStrategyCoordinates
{
public:
    static RobotTransform3d shapeToWorldSceneMm(
        const Pose6d& modelPose,
        const RobotBoundingBox3d& shapeBoundsMm = RobotBoundingBox3d());
    static Point3d shapePointMmToWorldMm(
        const gp_Pnt& shapePointMm,
        const Pose6d& modelPose,
        const RobotBoundingBox3d& shapeBoundsMm = RobotBoundingBox3d());
    static Point3d shapePointMmToWorldMm(
        const gp_Pnt& shapePointMm,
        const RobotTransform3d& shapeToWorldSceneMm);
    static Point3d shapeDirectionToWorld(
        const gp_Dir& shapeDirection,
        const Pose6d& modelPose,
        const RobotBoundingBox3d& shapeBoundsMm = RobotBoundingBox3d());
    static Point3d shapeDirectionToWorld(
        const gp_Dir& shapeDirection,
        const RobotTransform3d& shapeToWorldSceneMm);

    static Pose6d worldPoseToRobotBase(
        const Point3d& worldPointMm,
        const Point3d& worldTangent,
        const Point3d& worldNormal,
        const RobotTransform3d& worldToRobotBase);
};

#endif // _ROBOTTPSTRATEGY_COORDINATES_H_
