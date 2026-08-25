#ifndef _ROBOTKINEMATICS_ARM_FRAME_KINEMATICS_H_
#define _ROBOTKINEMATICS_ARM_FRAME_KINEMATICS_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "simulation/RobotProgramFrameContext.h"

/// UF/UT 与末端/程序 target 的变换工具（内部 m+deg）。
///
/// IK 帧约定（底层 RobWork/URDF 仅解法兰；用户可见逆解必须先转换，禁止把 TCP 当法兰传入）：
/// - 仿真/导出/指令点击：UF 下 TCP + 指令绑定 UT → motionInstructionToFlangeInBase
/// - 视口拖动 TCP：基座 TCP + 激活 UT → tcpInBaseToFlangeInBase
class ROBOTKINEMATICS_API RobotArmFrameKinematics
{
public:
    static bool isDefaultToolFrame(const RobotArmFrameEntry& entry);
    static bool isToolPoseEditable(const RobotArmFrameEntry& entry);

    /// 法兰位姿 + UT 偏置 → 基座下 TCP 位姿。
    static Pose6d toolTcpPoseInBase(const Pose6d& flangeInBase, const RobotArmFrameEntry& tool);

    /// UF 下 TCP 程序点 → 基座下法兰 IK 目标。
    static Pose6d tcpInUserFrameToFlangeInBase(
        const Pose6d& tcpInUserFrame,
        const RobotArmFrameEntry& userFrame,
        const RobotArmFrameEntry& toolFrame);

    /// 基座下法兰 → 当前 UF 下 TCP（示教写入 target）。
    static Pose6d flangeInBaseToTcpInUserFrame(
        const Pose6d& flangeInBase,
        const RobotArmFrameEntry& userFrame,
        const RobotArmFrameEntry& toolFrame);

    /// 基座下 TCP → 当前 UF 下 TCP。
    static Pose6d tcpInBaseToTcpInUserFrame(
        const Pose6d& tcpInBase,
        const RobotArmFrameEntry& userFrame);

    /// UF 下 TCP 程序点 → 基座下 TCP 世界位姿（视口显示）。
    static Pose6d tcpInUserFrameToTcpInBase(
        const Pose6d& tcpInUserFrame,
        const RobotArmFrameEntry& userFrame);

    /// 世界/基座下坐标系轴显示位姿（UF 用 poseInWorld，UT 用 FK 链）。
    static Pose6d frameAxisPoseInBase(
        const RobotArmFrameEntry& entry,
        const Pose6d& flangeInBase);

    /// 旧 UT world 偏置迁移：poseInFlange = inv(T_flange) * T_world_old。
    static Pose6d migrateToolPoseWorldToFlange(
        const Pose6d& toolPoseInWorld,
        const Pose6d& flangeInBase);

    /// 基座下 TCP → 基座下法兰（拖动 TCP 罗盘时 IK 用）。
    static Pose6d tcpInBaseToFlangeInBase(
        const Pose6d& tcpInBase,
        const RobotArmFrameEntry& toolFrame);

    /// 当前激活 UT 下的 TCP（基座系）。
    static Pose6d activeToolTcpInBase(
        const Pose6d& flangeInBase,
        const RobotArmFrameSet& frameSet);

    static const RobotArmFrameEntry* activeToolEntry(const RobotArmFrameSet& frameSet);

    static const RobotArmFrameEntry* resolveUserFrameEntry(
        const RobotArmFrameSet& frameSet,
        const RobotProgramFrameContext& context,
        const QString& entryId = QString());
    static const RobotArmFrameEntry* resolveToolFrameEntry(
        const RobotArmFrameSet& frameSet,
        const RobotProgramFrameContext& context,
        const QString& entryId = QString());

    /// 运动 IK 用 UT：优先指令绑定（含 Tool0）；仅空绑定时回退到程序上下文/当前激活 UT。
    static const RobotArmFrameEntry* resolveMotionToolFrameEntry(
        const RobotArmFrameSet& frameSet,
        const RobotProgramFrameContext& context,
        const QString& toolFrameEntryId);

    /// 运动指令 target/via → 基座下 TCP（视口点位）。
    static Pose6d motionTargetToTcpInBase(
        const Pose6d& storedPose,
        bool inUserFrame,
        const RobotArmFrameSet& frameSet,
        const RobotProgramFrameContext& context,
        const QString& userFrameEntryId = QString());

    /// 运动指令 target/via → 基座下法兰 IK 目标。
    static Pose6d motionTargetToFlangeInBase(
        const Pose6d& storedPose,
        bool inUserFrame,
        const RobotArmFrameSet& frameSet,
        const RobotProgramFrameContext& context,
        const QString& userFrameEntryId = QString(),
        const QString& toolFrameEntryId = QString());

    /// 运动指令 target/via → 基座下法兰 IK 目标（读取 instruction 内 UF/UT 绑定）。
    static Pose6d motionInstructionToFlangeInBase(
        const RobotMotionInstruction& instruction,
        const Pose6d& storedPose,
        const RobotArmFrameSet& frameSet,
        const RobotProgramFrameContext& context);

    /// 运动指令 target/via → 基座下 TCP（笛卡尔规划、视口点位）。
    static Pose6d motionInstructionToTcpInBase(
        const RobotMotionInstruction& instruction,
        const Pose6d& storedPose,
        const RobotArmFrameSet& frameSet,
        const RobotProgramFrameContext& context);

    /// 便捷重载：frameContext 取 frameSet 当前激活 UF/UT。
    static Pose6d motionInstructionToFlangeInBase(
        const RobotMotionInstruction& instruction,
        const Pose6d& storedPose,
        const RobotArmFrameSet& frameSet);

    /// 便捷重载：frameContext 取 frameSet 当前激活 UF/UT。
    static Pose6d motionInstructionToTcpInBase(
        const RobotMotionInstruction& instruction,
        const Pose6d& storedPose,
        const RobotArmFrameSet& frameSet);
};

#endif // _ROBOTKINEMATICS_ARM_FRAME_KINEMATICS_H_
