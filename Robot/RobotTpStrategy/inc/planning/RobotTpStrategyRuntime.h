#ifndef _ROBOTTPSTRATEGY_RUNTIME_H_
#define _ROBOTTPSTRATEGY_RUNTIME_H_
#include "RobotExport.h"

#include "planning/RobotTpStrategyTypes.h"

#include <vector>

class ROBOTTPSTRATEGY_API RobotTpStrategyRuntime
{
public:
    RobotTpStrategyPlanningResult execute(
        const RobotTpStrategyProcessRecipe& recipe,
        const std::vector<RobotTpStrategySelectedEntity>& entities,
        const RobotTpStrategyEnvironment& environment,
        bool includeCreateNodes = true) const;

    /// 跳过离散和加工节点，只用缓存的路径点生成进刀、加工、退刀位姿。
    RobotTpStrategyPlanningResult executeCreateOnly(
        const RobotTpStrategyProcessRecipe& recipe,
        const std::vector<RobotTpStrategySelectedEntity>& entities,
        const RobotTpStrategyEnvironment& environment,
        const std::vector<std::vector<RobotTpStrategyPathPoint>>& pathPointGroups) const;
};

#endif // _ROBOTTPSTRATEGY_RUNTIME_H_
