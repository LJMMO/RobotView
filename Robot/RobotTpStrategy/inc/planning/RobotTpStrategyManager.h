#ifndef _ROBOTTPSTRATEGY_MANAGER_H_
#define _ROBOTTPSTRATEGY_MANAGER_H_
#include "RobotExport.h"

#include "planning/RobotTpStrategyPipeline.h"

#include <QHash>
#include <QString>
#include <memory>

/// 读取 StrategyConfig.csv，按「策略名称」创建策略（仿 HPLTPStrategyManager）。
class ROBOTTPSTRATEGY_API RobotTpStrategyManager
{
public:
    static RobotTpStrategyManager& instance();

    void reloadFromResourceRoot(const QString& resourceRoot);
    std::unique_ptr<RobotTpStrategyBase> createByDisplayName(const QString& displayName) const;

private:
    RobotTpStrategyManager() = default;
    void ensureLoaded() const;

    mutable QString resourceRoot_;
    mutable bool loaded_ = false;
    mutable QHash<QString, QString> displayToClass_;
};

#endif // _ROBOTTPSTRATEGY_MANAGER_H_
