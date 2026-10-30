#include "planning/RobotTpStrategyRuntime.h"

#include "planning/RobotTpStrategyPipeline.h"

RobotTpStrategyPlanningResult RobotTpStrategyRuntime::execute(
    const RobotTpStrategyProcessRecipe& recipe,
    const std::vector<RobotTpStrategySelectedEntity>& entities,
    const RobotTpStrategyEnvironment& environment,
    bool includeCreateNodes) const
{
    RobotTpStrategyPipeline pipeline;
    return pipeline.execute(recipe, entities, environment, includeCreateNodes);
}

RobotTpStrategyPlanningResult RobotTpStrategyRuntime::executeCreateOnly(
    const RobotTpStrategyProcessRecipe& recipe,
    const std::vector<RobotTpStrategySelectedEntity>& entities,
    const RobotTpStrategyEnvironment& environment,
    const std::vector<std::vector<RobotTpStrategyPathPoint>>& pathPointGroups) const
{
    RobotTpStrategyPipeline pipeline;
    return pipeline.execute(recipe, entities, environment, true, &pathPointGroups);
}
