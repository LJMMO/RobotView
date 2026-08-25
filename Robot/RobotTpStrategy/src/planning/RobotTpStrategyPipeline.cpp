#include "planning/RobotTpStrategyPipeline.h"

#include "planning/RobotTpStrategyFactory.h"
#include "planning/RobotTpStrategyHelpers.h"

namespace
{
void appendContextResult(
    const RobotTpStrategyPlanningContext& context,
    RobotTpStrategyPlanningResult& result)
{
    result.previewPosesMeters.insert(
        result.previewPosesMeters.end(),
        context.previewPosesMeters.begin(),
        context.previewPosesMeters.end());
    result.approachPosesMeters.insert(
        result.approachPosesMeters.end(),
        context.approachPosesMeters.begin(),
        context.approachPosesMeters.end());
    result.machiningPosesMeters.insert(
        result.machiningPosesMeters.end(),
        context.machiningPosesMeters.begin(),
        context.machiningPosesMeters.end());
    result.retractPosesMeters.insert(
        result.retractPosesMeters.end(),
        context.retractPosesMeters.begin(),
        context.retractPosesMeters.end());
}
} // namespace

bool RobotTpStrategyPipeline::executeNode(
    const RobotTpStrategyNodeSummary& node,
    RobotTpStrategyPlanningContext& context,
    QString& errorMessage) const
{
    robotTpApplyNodeParams(context, node);
    const std::unique_ptr<RobotTpStrategyBase> strategy =
        robotTpCreateStrategyByName(node.displayName.isEmpty() ? node.name : node.displayName);
    if (!strategy)
    {
        errorMessage = QStringLiteral("未知策略: %1").arg(node.name);
        return false;
    }
    return strategy->process(context, errorMessage);
}

RobotTpStrategyPlanningResult RobotTpStrategyPipeline::execute(
    const RobotTpStrategyProcessRecipe& recipe,
    const std::vector<RobotTpStrategySelectedEntity>& entities,
    const RobotTpStrategyEnvironment& environment,
    bool includeCreateNodes) const
{
    RobotTpStrategyPlanningResult result;
    if (!recipe.valid)
    {
        result.message = QStringLiteral("工艺配方无效");
        return result;
    }
    if (entities.empty())
    {
        result.message = QStringLiteral("请至少选择一个 CAD 特征");
        return result;
    }

    QString groupError;
    const std::vector<std::vector<RobotTpStrategySelectedEntity>> entityGroups =
        robotTpStrategy::groupEntitiesForPipelineExecution(entities, environment, groupError);
    if (!groupError.isEmpty())
    {
        result.message = groupError;
        return result;
    }
    if (entityGroups.empty())
    {
        result.message = QStringLiteral("请至少选择一个 CAD 特征");
        return result;
    }

    RobotTpStrategyPlanningResult merged;
    for (const std::vector<RobotTpStrategySelectedEntity>& group : entityGroups)
    {
        RobotTpStrategyPlanningContext context;
        context.environment = environment;
        context.recipe = recipe;

        QString resolveError;
        if (!robotTpStrategy::resolvePlanningEntities(context, group, resolveError))
        {
            result.message = resolveError;
            return result;
        }

        for (const RobotTpStrategyNodeSummary& node : recipe.nodes)
        {
            if (!includeCreateNodes && node.operationType == RobotTpStrategyOperationType::Create)
            {
                continue;
            }

            QString nodeError;
            if (!executeNode(node, context, nodeError))
            {
                result.message = nodeError;
                return result;
            }
        }

        appendContextResult(context, merged);
    }

    if (merged.machiningPosesMeters.empty() && merged.previewPosesMeters.empty() &&
        merged.approachPosesMeters.empty() && merged.retractPosesMeters.empty())
    {
        result.message = QStringLiteral("规划完成，但未生成点位");
        return result;
    }

    merged.success = true;
    if (!merged.machiningPosesMeters.empty())
    {
        merged.message =
            QStringLiteral("规划成功，生成 %1 个加工点").arg(merged.machiningPosesMeters.size());
    }
    else
    {
        merged.message =
            QStringLiteral("规划成功，预显示 %1 个点").arg(merged.previewPosesMeters.size());
    }
    return merged;
}
