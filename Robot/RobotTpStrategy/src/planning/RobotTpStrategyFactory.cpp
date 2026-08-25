#include "planning/RobotTpStrategyFactory.h"

#include "planning/RobotTpStrategyManager.h"
#include "planning/RobotTpStrategyProcessCatalog.h"
#include "planning/RobotTpStrategyHelpers.h"

std::unique_ptr<RobotTpStrategyBase> robotTpCreateStrategyByName(const QString& strategyName)
{
    return RobotTpStrategyManager::instance().createByDisplayName(strategyName);
}

void robotTpApplyNodeParams(RobotTpStrategyPlanningContext& context, const RobotTpStrategyNodeSummary& node)
{
    context.nodeParams = node.params;
    context.discretizeStepMm = robotTpStrategy::paramDouble(
        context.nodeParams,
        {QStringLiteral("step"),
         QStringLiteral("均匀离散线段数"),
         QStringLiteral("误差/弦高"),
         QStringLiteral("误差/弦高(mm)")},
        context.discretizeStepMm);
    context.faceStepMm = robotTpStrategy::paramDouble(
        context.nodeParams,
        {QStringLiteral("faceStep"),
         QStringLiteral("曲面离散间距"),
         QStringLiteral("曲面离散间距(mm)")},
        context.faceStepMm);
    context.approachOffsetMm = robotTpStrategy::paramDouble(
        context.nodeParams,
        {QStringLiteral("offset"),
         QStringLiteral("distance"),
         QStringLiteral("approachOffset"),
         QStringLiteral("进刀")},
        context.approachOffsetMm);
    context.retractOffsetMm = robotTpStrategy::paramDouble(
        context.nodeParams,
        {QStringLiteral("offset"),
         QStringLiteral("distance"),
         QStringLiteral("retractOffset"),
         QStringLiteral("退刀")},
        context.retractOffsetMm);
    context.postureRotationDeg = robotTpStrategy::paramDouble(
        context.nodeParams,
        {QStringLiteral("angle"),
         QStringLiteral("旋转"),
         QStringLiteral("起点旋转角度(°)"),
         QStringLiteral("起点旋转角度")},
        context.postureRotationDeg);
}
