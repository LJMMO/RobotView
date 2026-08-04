#ifndef _ROBOTKINEMATICS_MOTION_INSTRUCTION_H_
#define _ROBOTKINEMATICS_MOTION_INSTRUCTION_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "simulation/RobotMotionInstructionType.h"

#include <QString>

struct ROBOTKINEMATICS_API RobotMotionInstruction
{
    QString name;
    RobotMotionInstructionType type = RobotMotionInstructionType::P2P;
    Pose6d target{};
    /// Circular 仅存中间点；起点不保存，仿真时取上一条运动指令 target（无则当前末端）。
    Pose6d via{};
    // 内部仿真插值时长（界面不再暴露）
    int durationMs = 2000;
    // 关联三维点位场景对象 id（运动指令 target 三轴），空表示无点位
    QString sceneObjectId;
    // Circular 中间点三轴；其它指令为空
    QString viaSceneObjectId;
    /// On / Off：信号名（如 DO1）；其它指令可为空。
    QString actionSignal;
    /// AttachFrame：被挂接坐标系 id。
    QString attachFrameId;
    /// AttachFrame：父坐标系 id。
    QString attachParentId;
};

#endif // _ROBOTKINEMATICS_MOTION_INSTRUCTION_H_
