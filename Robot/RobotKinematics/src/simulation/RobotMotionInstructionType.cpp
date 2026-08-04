#include "simulation/RobotMotionInstructionType.h"

QString robotInstructionCategoryLabel(RobotInstructionCategory category)
{
    switch (category)
    {
    case RobotInstructionCategory::Motion:
        return QStringLiteral("运动");
    case RobotInstructionCategory::Logic:
        return QStringLiteral("逻辑");
    }
    return QStringLiteral("未知");
}

QString robotMotionInstructionTypeLabel(RobotMotionInstructionType type)
{
    switch (type)
    {
    case RobotMotionInstructionType::P2P:
        return QStringLiteral("P2P");
    case RobotMotionInstructionType::Linear:
        return QStringLiteral("Linear");
    case RobotMotionInstructionType::Circular:
        return QStringLiteral("Circular");
    case RobotMotionInstructionType::Wait:
        return QStringLiteral("Wait");
    case RobotMotionInstructionType::On:
        return QStringLiteral("On");
    case RobotMotionInstructionType::Off:
        return QStringLiteral("Off");
    case RobotMotionInstructionType::AttachFrame:
        return QStringLiteral("AttachFrame");
    }
    return QStringLiteral("未知");
}

RobotInstructionCategory robotInstructionCategoryOf(RobotMotionInstructionType type)
{
    return robotInstructionIsLogic(type)
        ? RobotInstructionCategory::Logic
        : RobotInstructionCategory::Motion;
}

bool robotInstructionIsMotion(RobotMotionInstructionType type)
{
    return type == RobotMotionInstructionType::P2P ||
           type == RobotMotionInstructionType::Linear ||
           type == RobotMotionInstructionType::Circular;
}

bool robotInstructionIsLogic(RobotMotionInstructionType type)
{
    return type == RobotMotionInstructionType::Wait ||
           type == RobotMotionInstructionType::On ||
           type == RobotMotionInstructionType::Off ||
           type == RobotMotionInstructionType::AttachFrame;
}
