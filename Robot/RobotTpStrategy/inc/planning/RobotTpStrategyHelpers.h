#ifndef _ROBOTTPSTRATEGY_HELPERS_H_
#define _ROBOTTPSTRATEGY_HELPERS_H_
#include "RobotExport.h"

#include "planning/RobotTpStrategyPipeline.h"

#include <gp_Ax1.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <QJsonObject>
#include <QString>
#include <QStringList>

#include <vector>

namespace robotTpStrategy
{
ROBOTTPSTRATEGY_API double paramDouble(const QJsonObject& object, const QStringList& keys, double fallback);
ROBOTTPSTRATEGY_API int paramInt(const QJsonObject& object, const QStringList& keys, int fallback);
ROBOTTPSTRATEGY_API bool paramBool(const QJsonObject& object, const QStringList& keys, bool fallback);
ROBOTTPSTRATEGY_API QString paramString(const QJsonObject& object, const QStringList& keys, const QString& fallback);

ROBOTTPSTRATEGY_API double ctxDouble(const RobotTpStrategyPlanningContext& context, const QStringList& keys, double fallback);
ROBOTTPSTRATEGY_API int ctxInt(const RobotTpStrategyPlanningContext& context, const QStringList& keys, int fallback);
ROBOTTPSTRATEGY_API bool ctxBool(const RobotTpStrategyPlanningContext& context, const QStringList& keys, bool fallback);
ROBOTTPSTRATEGY_API QString ctxString(const RobotTpStrategyPlanningContext& context, const QStringList& keys, const QString& fallback);

ROBOTTPSTRATEGY_API void fillPathPointPose(RobotTpStrategyPlanningContext& context, RobotTpStrategyPathPoint& point);
ROBOTTPSTRATEGY_API void ensurePathPoses(RobotTpStrategyPlanningContext& context);

ROBOTTPSTRATEGY_API gp_Vec toolAxisX(const gp_Dir& tangent);
ROBOTTPSTRATEGY_API gp_Vec toolAxisY(const gp_Dir& tangent, const gp_Dir& normal);
ROBOTTPSTRATEGY_API gp_Vec toolAxisZ(const gp_Dir& normal);
ROBOTTPSTRATEGY_API gp_Vec offsetAlongTool(
    const gp_Dir& tangent,
    const gp_Dir& normal,
    double dxMm,
    double dyMm,
    double dzMm);
ROBOTTPSTRATEGY_API gp_Vec worldAxisOffset(const QString& direction, double distanceMm);
ROBOTTPSTRATEGY_API gp_Vec toolAxisOffset(
    const RobotTpStrategyPathPoint& point,
    const QString& direction,
    double distanceMm);

ROBOTTPSTRATEGY_API bool requirePath(
    const RobotTpStrategyPlanningContext& context,
    QString& errorMessage,
    const QString& action);
ROBOTTPSTRATEGY_API void resolveIndexRange(
    int count,
    int startNumber,
    int endNumber,
    int& beginInclusive,
    int& endInclusive);
ROBOTTPSTRATEGY_API gp_Dir rotateDir(const gp_Dir& direction, const gp_Ax1& axis, double angleRad);
ROBOTTPSTRATEGY_API void reversePath(std::vector<RobotTpStrategyPathPoint>& points);

ROBOTTPSTRATEGY_API bool applyCopy(
    RobotTpStrategyPlanningContext& context,
    QString& errorMessage,
    const QString& refFrame,
    const QString& direction,
    int copyCount,
    double offsetDistanceMm,
    bool reverseOddCopies);
ROBOTTPSTRATEGY_API bool projectPathOntoEntityFace(
    RobotTpStrategyPlanningContext& context,
    bool preservePosture);

ROBOTTPSTRATEGY_API Pose6d poseFromShape(
    RobotTpStrategyPlanningContext& context,
    const gp_Pnt& shapePointMm,
    const gp_Dir& tangent,
    const gp_Dir& normal);
ROBOTTPSTRATEGY_API Pose6d offsetPoseAlongToolZ(const Pose6d& pose, double offsetMm);
ROBOTTPSTRATEGY_API std::vector<gp_Pnt> sampleArcInToolZPlane(
    const gp_Pnt& from,
    const gp_Pnt& to,
    const gp_Dir& toolZ,
    int segmentCount);
ROBOTTPSTRATEGY_API void maybeReverseByFeed(RobotTpStrategyPlanningContext& context);
ROBOTTPSTRATEGY_API void maybeReversePathSegment(
    RobotTpStrategyPlanningContext& context,
    std::vector<RobotTpStrategyPathPoint>& points);
ROBOTTPSTRATEGY_API bool resolvePlanningEntities(
    RobotTpStrategyPlanningContext& context,
    const std::vector<RobotTpStrategySelectedEntity>& entities,
    QString& errorMessage);
ROBOTTPSTRATEGY_API const TopoDS_Shape* resolvedShapeForDataObject(
    const RobotTpStrategyPlanningContext& context,
    const QString& dataObjectId);
ROBOTTPSTRATEGY_API std::vector<std::vector<RobotTpStrategySelectedEntity>> groupEntitiesForPipelineExecution(
    const std::vector<RobotTpStrategySelectedEntity>& entities,
    const RobotTpStrategyEnvironment& environment,
    QString& errorMessage);
} // namespace robotTpStrategy

#endif // _ROBOTTPSTRATEGY_HELPERS_H_
