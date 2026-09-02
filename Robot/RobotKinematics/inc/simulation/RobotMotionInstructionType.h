#ifndef _ROBOTKINEMATICS_MOTION_INSTRUCTION_TYPE_H_
#define _ROBOTKINEMATICS_MOTION_INSTRUCTION_TYPE_H_
#include "RobotExport.h"

#include <QString>

// 指令类别（界面下拉）
enum class RobotInstructionCategory
{
    Motion = 0,
    Logic,
    General,
};

/// 与 RobWork rwlibs::task::MotionType / ActionType 对齐的标准指令。
/// 运动：P2P=0, Linear=1, Circular=2（与 MotionType 一致）。
/// 逻辑：Wait=3（原 Action，对应 ActionType::User 等待）；
///       On=4 / Off=5（对应 ActionType::On/Off）。
/// 逻辑：Wait=3；On=4 / Off=5；SetUserFrame=6；SetToolFrame=9；Set=10。
/// 通用：Call=7；Group=8。
enum class RobotMotionInstructionType
{
    P2P = 0,
    Linear = 1,
    Circular = 2,
    Wait = 3,
    On = 4,
    Off = 5,
    SetUserFrame = 6,
    Call = 7,
    Group = 8,
    SetToolFrame = 9,
    Set = 10,
};

enum class RobotWaitMode
{
    Time = 0,
    IoSignal = 1,
    RegisterEqual = 2
};

ROBOTKINEMATICS_API QString robotInstructionCategoryLabel(RobotInstructionCategory category);
ROBOTKINEMATICS_API QString robotMotionInstructionTypeLabel(RobotMotionInstructionType type);
ROBOTKINEMATICS_API RobotInstructionCategory robotInstructionCategoryOf(RobotMotionInstructionType type);
ROBOTKINEMATICS_API bool robotInstructionIsMotion(RobotMotionInstructionType type);
ROBOTKINEMATICS_API bool robotInstructionIsLogic(RobotMotionInstructionType type);
ROBOTKINEMATICS_API bool robotInstructionIsGeneral(RobotMotionInstructionType type);

#endif // _ROBOTKINEMATICS_MOTION_INSTRUCTION_TYPE_H_
