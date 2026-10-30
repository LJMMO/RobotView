#ifndef _ROBOTTPSTRATEGY_FACTORY_H_
#define _ROBOTTPSTRATEGY_FACTORY_H_

#include "planning/RobotTpStrategyPipeline.h"

#include <memory>

/// 按 StrategyConfig.csv / NodeWidget 中文策略名创建实例（委托 RobotTpStrategyManager）。
ROBOTTPSTRATEGY_API std::unique_ptr<RobotTpStrategyBase> robotTpCreateStrategyByName(const QString& strategyName);

/// 将节点参数写入 context.nodeParams，并同步常用标量字段。
ROBOTTPSTRATEGY_API void robotTpApplyNodeParams(
    RobotTpStrategyPlanningContext& context,
    const RobotTpStrategyNodeSummary& node);

#endif // _ROBOTTPSTRATEGY_FACTORY_H_
