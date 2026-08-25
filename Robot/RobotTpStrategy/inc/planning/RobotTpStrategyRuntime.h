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
};

#endif // _ROBOTTPSTRATEGY_RUNTIME_H_
