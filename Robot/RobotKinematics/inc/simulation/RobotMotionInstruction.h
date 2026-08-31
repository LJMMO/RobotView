#ifndef _ROBOTKINEMATICS_MOTION_INSTRUCTION_H_
#define _ROBOTKINEMATICS_MOTION_INSTRUCTION_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "simulation/RobotMotionInstructionType.h"

#include <QString>
#include <QMetaType>

struct ROBOTKINEMATICS_API RobotMotionInstruction
{
    QString name;
    RobotMotionInstructionType type = RobotMotionInstructionType::P2P;
    Pose6d target{};
    /// Circular 中间点（UF 下 TCP）；起点不保存，仿真时取上一条运动指令 target（无则当前 TCP）。
    Pose6d via{};
    // 内部仿真插值时长（界面不再暴露）
    int durationMs = 2000;
    // 关联三维点位场景对象 id（运动指令 target 三轴），空表示无点位
    QString sceneObjectId;
    // Circular 中间点三轴；其它指令为空
    QString viaSceneObjectId;
    /// On / Off / Set / Wait：信号名（如 DO1 / SIG-1）；其它指令可为空。
    QString actionSignal;
    /// Wait：等待模式。
    RobotWaitMode waitMode = RobotWaitMode::Time;
    /// Set 写入值；Wait IO 期望 0/1；Wait 寄存器等于的目标值。
    int actionValue = 0;
    /// Call：被调用的程序 id（RobotArmProgramSet 内程序条目 id）。
    QString calledProgramId;
    /// SetUserFrame / SetToolFrame：引用 RobotArmFrameSet 条目 id。
    QString frameEntryId;
    /// true：target/via 为 UF 下 UT 原点（TCP）六自由度；false 为旧版基座法兰位姿（加载后需迁移）。
    bool targetInUserFrame = false;
    /// 示教时绑定的 UF/UT；空则仿真/导出回退到运行时 frameContext。
    QString userFrameEntryId;
    QString toolFrameEntryId;
};

Q_DECLARE_METATYPE(RobotMotionInstruction)

#endif // _ROBOTKINEMATICS_MOTION_INSTRUCTION_H_
