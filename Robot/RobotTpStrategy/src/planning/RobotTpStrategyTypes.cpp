#include "planning/RobotTpStrategyTypes.h"

QString robotTpStrategyOperationTypeLabel(RobotTpStrategyOperationType type)
{
    switch (type)
    {
    case RobotTpStrategyOperationType::Discrete:
        return QStringLiteral("Discrete");
    case RobotTpStrategyOperationType::Processing:
        return QStringLiteral("Processing");
    case RobotTpStrategyOperationType::PreDisplay:
        return QStringLiteral("PreDisplay");
    case RobotTpStrategyOperationType::Create:
        return QStringLiteral("Create");
    default:
        return QStringLiteral("Unknown");
    }
}
