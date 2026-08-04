#include "simulation/RobotProgramSimulator.h"

#include "core/RobotRobWorkArmModel.h"
#include "core/RobotTransform3d.h"
#include "device/RobotArmDevice.h"
#include "simulation/RobotMotionInstructionType.h"

#include <algorithm>

RobotProgramSimulator::RobotProgramSimulator(QObject* parent)
    : QObject(parent)
{
    timer_.setInterval(16);
    connect(&timer_, &QTimer::timeout, this, &RobotProgramSimulator::onTick);
}

void RobotProgramSimulator::bindArm(const std::shared_ptr<RobotArmDevice>& arm)
{
    arm_ = arm;
    stopPlayback();
}

void RobotProgramSimulator::setProgram(const RobotRobotProgram& program)
{
    program_ = program;
    stopPlayback();
}

Pose6d RobotProgramSimulator::resolveInstructionStartPose(int instructionIndex) const
{
    for (int index = instructionIndex - 1; index >= 0; --index)
    {
        const RobotMotionInstruction& previous = program_.instructions()[index];
        if (robotInstructionIsMotion(previous.type))
        {
            return previous.target;
        }
    }
    if (arm_)
    {
        return arm_->endEffectorPose();
    }
    return Pose6d{};
}

void RobotProgramSimulator::failPlayback(const QString& reason)
{
    playing_ = false;
    timer_.stop();
    const QString message = reason.isEmpty()
        ? QStringLiteral("程序仿真失败")
        : reason;
    emit statusMessage(message);
    emit playbackFailed(message);
}

bool RobotProgramSimulator::play()
{
    if (!arm_)
    {
        failPlayback(QStringLiteral("未绑定机械臂"));
        return false;
    }
    if (program_.instructionCount() == 0)
    {
        failPlayback(QStringLiteral("程序为空"));
        return false;
    }
    if (!arm_->hasRobWorkModel() || !arm_->robWorkModel())
    {
        failPlayback(QStringLiteral("需要 RobWork 模型（请使用 URDF 机械臂）"));
        return false;
    }

    instructionIndex_ = 0;
    instructionStartPose_ = resolveInstructionStartPose(0);
    elapsedMs_ = 0;
    activeTrajectory_ = RobotProgramTrajectory{};

    QString error;
    if (!prepareCurrentInstruction(&error))
    {
        failPlayback(error.isEmpty()
            ? QStringLiteral("第 1 条指令轨迹规划失败")
            : QStringLiteral("第 1 条指令规划失败: %1").arg(error));
        return false;
    }

    playing_ = true;
    timer_.start();
    emit instructionIndexChanged(instructionIndex_);
    emit statusMessage(QStringLiteral("RobWork 程序仿真已开始"));
    return true;
}

void RobotProgramSimulator::pause()
{
    playing_ = false;
    timer_.stop();
    emit statusMessage(QStringLiteral("程序仿真已暂停"));
}

void RobotProgramSimulator::stopPlayback()
{
    playing_ = false;
    timer_.stop();
    instructionIndex_ = 0;
    elapsedMs_ = 0;
    activeTrajectory_ = RobotProgramTrajectory{};
    emit instructionIndexChanged(instructionIndex_);
}

void RobotProgramSimulator::stop()
{
    stopPlayback();
}

void RobotProgramSimulator::reset()
{
    stopPlayback();
    if (arm_)
    {
        arm_->restoreImportedJointValues();
        emit armUpdated();
        emit statusMessage(QStringLiteral("已重置到导入初始位姿"));
    }
    else
    {
        emit statusMessage(QStringLiteral("程序仿真已重置"));
    }
}

namespace
{
    RobotProgramTrajectory convertTrajectory(const RobotRobWorkQTrajectory& source)
    {
        RobotProgramTrajectory trajectory;
        trajectory.durationSec = source.durationSec;
        trajectory.samples.reserve(source.samples.size());
        for (const auto& sample : source.samples)
        {
            RobotProgramTimedQ item;
            item.timeSec = sample.timeSec;
            item.q = sample.q;
            trajectory.samples.push_back(std::move(item));
        }
        return trajectory;
    }

    bool posesNearlyEqual(const Pose6d& a, const Pose6d& b, double posTolM = 1.0e-6)
    {
        const double dx = a.x - b.x;
        const double dy = a.y - b.y;
        const double dz = a.z - b.z;
        return (dx * dx + dy * dy + dz * dz) <= posTolM * posTolM;
    }
}

bool RobotProgramSimulator::prepareCurrentInstruction(QString* errorMessage)
{
    activeTrajectory_ = RobotProgramTrajectory{};
    if (!arm_ || !arm_->hasRobWorkModel())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 模型不可用");
        }
        return false;
    }
    if (instructionIndex_ < 0 || instructionIndex_ >= program_.instructionCount())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("指令索引无效");
        }
        return false;
    }

    const RobotMotionInstruction& instruction = program_.instructions()[instructionIndex_];
    // RobWork Action 族：无轨迹，按时长保持当前关节；On/Off/AttachFrame 仅标记执行。
    if (robotInstructionIsLogic(instruction.type))
    {
        switch (instruction.type)
        {
        case RobotMotionInstructionType::Wait:
            emit statusMessage(QStringLiteral("执行 Wait (%1 ms)")
                .arg(std::max(100, instruction.durationMs)));
            break;
        case RobotMotionInstructionType::On:
            emit statusMessage(QStringLiteral("执行 On: %1")
                .arg(instruction.actionSignal.isEmpty()
                    ? QStringLiteral("(未指定信号)")
                    : instruction.actionSignal));
            break;
        case RobotMotionInstructionType::Off:
            emit statusMessage(QStringLiteral("执行 Off: %1")
                .arg(instruction.actionSignal.isEmpty()
                    ? QStringLiteral("(未指定信号)")
                    : instruction.actionSignal));
            break;
        case RobotMotionInstructionType::AttachFrame:
            emit statusMessage(QStringLiteral("执行 AttachFrame: %1 -> %2")
                .arg(instruction.attachFrameId.isEmpty()
                    ? QStringLiteral("(frame)")
                    : instruction.attachFrameId)
                .arg(instruction.attachParentId.isEmpty()
                    ? QStringLiteral("(parent)")
                    : instruction.attachParentId));
            break;
        default:
            break;
        }
        return true;
    }

    auto model = arm_->robWorkModel();
    const double durationSec = std::max(0.1, instruction.durationMs / 1000.0);
    const std::vector<double> qStart = arm_->jointValues();
    const RobotTransform3d goalTend = RobotTransform3d::fromPose(instruction.target);
    RobotRobWorkQTrajectory planned;

    // Cartesian 类指令（Linear / Circular）起点：上一条运动终点；贴近时用当前末端保连续。
    auto resolveCartesianStart = [&]() -> RobotTransform3d {
        const Pose6d resolvedStart = resolveInstructionStartPose(instructionIndex_);
        const Pose6d currentEe = arm_->endEffectorPose();
        instructionStartPose_ =
            posesNearlyEqual(resolvedStart, currentEe, 0.02) ? currentEe : resolvedStart;
        return RobotTransform3d::fromPose(instructionStartPose_);
    };

    switch (instruction.type)
    {
    case RobotMotionInstructionType::P2P:
    {
        // RobWork P2P：目标位姿 IK → 关节空间 LinearInterpolator。
        std::vector<double> qGoal;
        if (!model->inverseKinematics(goalTend, qStart, qGoal, errorMessage))
        {
            return false;
        }
        if (!model->planP2P(qStart, qGoal, durationSec, planned, errorMessage))
        {
            return false;
        }
        break;
    }
    case RobotMotionInstructionType::Linear:
    {
        // RobWork Linear：CartesianLinearInterpolator + 逐点 IK。
        const RobotTransform3d startTend = resolveCartesianStart();
        if (!model->planLinear(
                startTend,
                goalTend,
                qStart,
                durationSec,
                planned,
                errorMessage))
        {
            return false;
        }
        break;
    }
    case RobotMotionInstructionType::Circular:
    {
        // Circular：RobWork CircularInterpolator(起/中间点/终)，中间点定弧向，整段逐点 IK。
        const RobotTransform3d startTend = resolveCartesianStart();
        const Pose6d& startPose = instructionStartPose_;
        const Pose6d& viaPose = instruction.via;
        const Pose6d& endPose = instruction.target;
        auto formatMm = [](double meters) {
            return QString::number(meters * 1000.0, 'f', 1);
        };
        //emit statusMessage(QStringLiteral(
        //    "[Circular] 起点 X=%1 Y=%2 Z=%3 | 中间点 X=%4 Y=%5 Z=%6 | 终点 X=%7 Y=%8 Z=%9 mm")
        //    .arg(formatMm(startPose.x))
        //    .arg(formatMm(startPose.y))
        //    .arg(formatMm(startPose.z))
        //    .arg(formatMm(viaPose.x))
        //    .arg(formatMm(viaPose.y))
        //    .arg(formatMm(viaPose.z))
        //    .arg(formatMm(endPose.x))
        //    .arg(formatMm(endPose.y))
        //    .arg(formatMm(endPose.z)));

        if (posesNearlyEqual(startPose, viaPose) || posesNearlyEqual(viaPose, endPose))
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral(
                    "Circular 退化：中间点不能与起点或终点重合，请调整中间点");
            }
            return false;
        }
        if (!model->planCircular(
                startTend,
                RobotTransform3d::fromPose(viaPose),
                goalTend,
                qStart,
                durationSec,
                planned,
                errorMessage))
        {
            return false;
        }
        break;
    }
    default:
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未知运动指令");
        }
        return false;
    }

    activeTrajectory_ = convertTrajectory(planned);
    return true;
}

void RobotProgramSimulator::advanceInstruction()
{
    ++instructionIndex_;
    elapsedMs_ = 0;
    instructionStartPose_ = resolveInstructionStartPose(instructionIndex_);
    emit instructionIndexChanged(instructionIndex_);

    if (!playing_ || instructionIndex_ >= program_.instructionCount())
    {
        return;
    }

    QString error;
    if (!prepareCurrentInstruction(&error))
    {
        failPlayback(error.isEmpty()
            ? QStringLiteral("第 %1 条指令轨迹规划失败").arg(instructionIndex_ + 1)
            : QStringLiteral("第 %1 条指令规划失败: %2")
                .arg(instructionIndex_ + 1)
                .arg(error));
    }
}

void RobotProgramSimulator::onTick()
{
    if (!arm_ || !playing_ || instructionIndex_ >= program_.instructionCount())
    {
        pause();
        emit playbackFinished();
        return;
    }

    const RobotMotionInstruction& instruction = program_.instructions()[instructionIndex_];
    const int durationMs = std::max(100, instruction.durationMs);
    elapsedMs_ += timer_.interval();

    if (robotInstructionIsLogic(instruction.type))
    {
        emitCurrentState();
        if (elapsedMs_ >= durationMs)
        {
            if (instructionIndex_ + 1 >= program_.instructionCount())
            {
                pause();
                emit playbackFinished();
                emit statusMessage(QStringLiteral("程序仿真完成"));
                return;
            }
            advanceInstruction();
        }
        return;
    }

    std::vector<double> q;
    const double tSec = std::min(
        activeTrajectory_.durationSec,
        elapsedMs_ / 1000.0);
    if (!activeTrajectory_.sampleAt(tSec, q))
    {
        failPlayback(QStringLiteral("第 %1 条指令轨迹采样失败")
            .arg(instructionIndex_ + 1));
        return;
    }

    arm_->setJointValues(q);
    emitCurrentState();

    if (elapsedMs_ >= durationMs)
    {
        if (instructionIndex_ + 1 >= program_.instructionCount())
        {
            pause();
            emit playbackFinished();
            emit statusMessage(QStringLiteral("程序仿真完成"));
            return;
        }
        advanceInstruction();
    }
}

void RobotProgramSimulator::emitCurrentState()
{
    emit armUpdated();
}
