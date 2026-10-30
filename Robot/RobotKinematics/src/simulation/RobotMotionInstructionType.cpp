#include "simulation/RobotMotionInstructionType.h"

QString robotInstructionCategoryLabel(RobotInstructionCategory category)
{
    switch (category)
    {
    case RobotInstructionCategory::Motion:
        return QStringLiteral("运动");
    case RobotInstructionCategory::Logic:
        return QStringLiteral("逻辑");
    case RobotInstructionCategory::General:
        return QStringLiteral("通用");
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
    case RobotMotionInstructionType::Set:
        return QStringLiteral("Set");
    case RobotMotionInstructionType::SetUserFrame:
        return QStringLiteral("用户坐标系");
    case RobotMotionInstructionType::SetToolFrame:
        return QStringLiteral("工具坐标系");
    case RobotMotionInstructionType::Call:
        return QStringLiteral("CALL");
    case RobotMotionInstructionType::Group:
        return QStringLiteral("分组");
    }
    return QStringLiteral("未知");
}

RobotInstructionCategory robotInstructionCategoryOf(RobotMotionInstructionType type)
{
    if (robotInstructionIsGeneral(type))
    {
        return RobotInstructionCategory::General;
    }
    if (robotInstructionIsLogic(type))
    {
        return RobotInstructionCategory::Logic;
    }
    return RobotInstructionCategory::Motion;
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
           type == RobotMotionInstructionType::Set ||
           type == RobotMotionInstructionType::SetUserFrame ||
           type == RobotMotionInstructionType::SetToolFrame;
}

bool robotInstructionIsGeneral(RobotMotionInstructionType type)
{
    return type == RobotMotionInstructionType::Call ||
           type == RobotMotionInstructionType::Group;
}
