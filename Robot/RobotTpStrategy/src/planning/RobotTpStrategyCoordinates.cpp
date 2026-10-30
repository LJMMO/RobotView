#include "planning/RobotTpStrategyCoordinates.h"



#include <cmath>



namespace

{

Point3d gpToPoint3d(const gp_Pnt& point)

{

    return {point.X(), point.Y(), point.Z()};

}



Point3d gpDirToPoint3d(const gp_Dir& direction)

{

    return {direction.X(), direction.Y(), direction.Z()};

}



Point3d normalizeVector(const Point3d& vector)

{

    const double length = std::sqrt(vector.x * vector.x + vector.y * vector.y + vector.z * vector.z);

    if (length <= 1.0e-9)

    {

        return {1.0, 0.0, 0.0};

    }

    return {vector.x / length, vector.y / length, vector.z / length};

}



Point3d cross(const Point3d& a, const Point3d& b)

{

    return {

        a.y * b.z - a.z * b.y,

        a.z * b.x - a.x * b.z,

        a.x * b.y - a.y * b.x};

}

} // namespace



RobotTransform3d RobotTpStrategyCoordinates::shapeToWorldSceneMm(

    const Pose6d& modelPose,

    const RobotBoundingBox3d& shapeBoundsMm)

{

    const RobotTransform3d poseTransform = RobotTransform3d::fromPose(modelPose);

    // CAD 场景模型的 pose 来自 OSG wrapper，平移单位为场景 mm（非 SI 米）。

    const RobotTransform3d wrapperTransform = RobotTransform3d::fromRt(

        poseTransform.rotation(),

        {modelPose.x, modelPose.y, modelPose.z});



    if (!shapeBoundsMm.valid())

    {

        return wrapperTransform;

    }



    const Point3d center = shapeBoundsMm.center();

    const RobotTransform3d contentOffset = RobotTransform3d::fromRt(

        {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0},

        {-center.x, -center.y, -center.z});



    return wrapperTransform.multiply(contentOffset);

}



Point3d RobotTpStrategyCoordinates::shapePointMmToWorldMm(

    const gp_Pnt& shapePointMm,

    const Pose6d& modelPose,

    const RobotBoundingBox3d& shapeBoundsMm)

{

    return shapePointMmToWorldMm(shapePointMm, shapeToWorldSceneMm(modelPose, shapeBoundsMm));

}



Point3d RobotTpStrategyCoordinates::shapePointMmToWorldMm(

    const gp_Pnt& shapePointMm,

    const RobotTransform3d& shapeToWorldSceneMm)

{

    return shapeToWorldSceneMm.transformPoint(gpToPoint3d(shapePointMm));

}



Point3d RobotTpStrategyCoordinates::shapeDirectionToWorld(

    const gp_Dir& shapeDirection,

    const Pose6d& modelPose,

    const RobotBoundingBox3d& shapeBoundsMm)

{

    return shapeDirectionToWorld(shapeDirection, shapeToWorldSceneMm(modelPose, shapeBoundsMm));

}



Point3d RobotTpStrategyCoordinates::shapeDirectionToWorld(

    const gp_Dir& shapeDirection,

    const RobotTransform3d& shapeToWorldSceneMm)

{

    const auto rotation = shapeToWorldSceneMm.rotation();

    const Point3d local = gpDirToPoint3d(shapeDirection);

    const std::array<double, 3> localArray = {local.x, local.y, local.z};

    const std::array<double, 3> world = MathUtils::rotationMultiplyVector(rotation, localArray);

    return normalizeVector({world[0], world[1], world[2]});

}



Pose6d RobotTpStrategyCoordinates::worldPoseToRobotBase(

    const Point3d& worldPointMm,

    const Point3d& worldTangent,

    const Point3d& worldNormal,

    const RobotTransform3d& worldToRobotBase)

{

    const Point3d xAxis = normalizeVector(worldTangent);

    Point3d zAxis = normalizeVector(worldNormal);

    Point3d yAxis = normalizeVector(cross(zAxis, xAxis));

    zAxis = normalizeVector(cross(xAxis, yAxis));



    const RobotTransform3d worldTool = RobotTransform3d::fromRt(

        {

            xAxis.x,

            yAxis.x,

            zAxis.x,

            xAxis.y,

            yAxis.y,

            zAxis.y,

            xAxis.z,

            yAxis.z,

            zAxis.z,

        },

        {worldPointMm.x, worldPointMm.y, worldPointMm.z});



    return worldToRobotBase.multiply(worldTool).toPose();

}

