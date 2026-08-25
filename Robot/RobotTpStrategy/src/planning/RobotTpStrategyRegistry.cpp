#include "planning/RobotTpStrategyRegistry.h"

#include <QHash>

RobotTpStrategyRegistry& RobotTpStrategyRegistry::instance()
{
    static RobotTpStrategyRegistry registry;
    return registry;
}

void RobotTpStrategyRegistry::registerStrategy(const QString& className, RobotTpStrategyCreator creator)
{
    creators_.insert(className, std::move(creator));
}

RobotTpStrategyCreator RobotTpStrategyRegistry::creator(const QString& className) const
{
    return creators_.value(className);
}

bool RobotTpStrategyRegistry::isRegistered(const QString& className) const
{
    return creators_.contains(className);
}
