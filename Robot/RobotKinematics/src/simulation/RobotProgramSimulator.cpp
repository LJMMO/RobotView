#include "simulation/RobotProgramSimulator.h"

#include "core/RobotRobWorkArmModel.h"
#include "core/RobotTransform3d.h"
#include "device/RobotArmDevice.h"
#include "simulation/RobotMotionInstructionType.h"
#include "simulation/RobotArmFrameKinematics.h"
#include "simulation/RobotProgramFrameContext.h"

#include <algorithm>

namespace
{
    constexpr int kMaxCallDepth = 16;
}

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

void RobotProgramSimulator::setProgramSet(const RobotArmProgramSet& programSet)
{
    programSet_ = programSet;
}

void RobotProgramSimulator::setFrameSet(const RobotArmFrameSet& frameSet)
{
    frameSet_ = frameSet;
    frameContext_ = RobotProgramFrameContext::fromFrameSet(frameSet_);
}

void RobotProgramSimulator::setProgram(const RobotRobotProgram& program)
{
    program_ = program;
    stopPlayback();
}

Pose6d RobotProgramSimulator::resolveFlangeGoalPose(
    const RobotMotionInstruction& instruction,
    const Pose6d& storedPose) const
{
    return RobotArmFrameKinematics::motionInstructionToFlangeInBase(
        instruction,
        storedPose,
        frameSet_,
        frameContext_);
}

Pose6d RobotProgramSimulator::resolveInstructionStartFlangeInBase(int instructionIndex) const
{
    for (int index = instructionIndex - 1; index >= 0; --index)
    {
        const RobotMotionInstruction& previous = program_.instructions()[index];
        if (robotInstructionIsMotion(previous.type))
        {
            return resolveFlangeGoalPose(previous, previous.target);
        }
    }
    if (arm_)
    {
        return arm_->endEffectorPose();
    }
    return Pose6d{};
}

Pose6d RobotProgramSimulator::resolveInstructionStartTcpInBase(int instructionIndex) const
{
    for (int index = instructionIndex - 1; index >= 0; --index)
    {
        const RobotMotionInstruction& previous = program_.instructions()[index];
        if (robotInstructionIsMotion(previous.type))
        {
            return RobotArmFrameKinematics::motionInstructionToTcpInBase(
                previous,
                previous.target,
                frameSet_,
                frameContext_);
        }
    }
    if (arm_)
    {
        return RobotArmFrameKinematics::activeToolTcpInBase(arm_->endEffectorPose(), frameSet_);
    }
    return Pose6d{};
}

void RobotProgramSimulator::failPlayback(const QString& reason)
{
    playing_ = false;
    timer_.stop();
    if (!callStack_.isEmpty() || currentProgramId_ != programSet_.activeProgramId())
    {
        callStack_.clear();
        if (const RobotArmProgramEntry* entry = programSet_.findEntry(programSet_.activeProgramId()))
        {
            program_ = entry->program;
            currentProgramId_ = programSet_.activeProgramId();
            emit simulationProgramFocusChanged(currentProgramId_);
        }
    }
    else
    {
        callStack_.clear();
    }
    const QString message = reason.isEmpty()
        ? QStringLiteral("程序仿真失败")
        : reason;
    emit statusMessage(message);
    emit playbackFailed(message);
}

void RobotProgramSimulator::setPlaybackSpeed(double speed)
{
    playbackSpeed_ = std::max(0.1, speed);
}

void RobotProgramSimulator::setLogicIoHandler(LogicIoHandler handler)
{
    logicIoHandler_ = std::move(handler);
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

    callStack_.clear();
    currentProgramId_ = programSet_.activeProgramId();
    frameContext_ = RobotProgramFrameContext::fromFrameSet(frameSet_);
    instructionIndex_ = 0;
    instructionStartTcpInBase_ = resolveInstructionStartTcpInBase(0);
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
    if (!callStack_.isEmpty() || currentProgramId_ != programSet_.activeProgramId())
    {
        callStack_.clear();
        if (const RobotArmProgramEntry* entry = programSet_.findEntry(programSet_.activeProgramId()))
        {
            program_ = entry->program;
            currentProgramId_ = programSet_.activeProgramId();
            emit simulationProgramFocusChanged(currentProgramId_);
        }
    }
    else
    {
        callStack_.clear();
    }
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

bool RobotProgramSimulator::enterCalledProgram(
    const RobotMotionInstruction& instruction,
    QString* errorMessage)
{
    if (instruction.calledProgramId.isEmpty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("CALL 未指定目标程序");
        }
        return false;
    }

    const RobotArmProgramEntry* entry = programSet_.findEntry(instruction.calledProgramId);
    if (!entry)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("CALL 找不到程序: %1").arg(instruction.calledProgramId);
        }
        return false;
    }
    if (entry->program.instructionCount() == 0)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("CALL 目标程序为空: %1").arg(entry->name);
        }
        return false;
    }
    if (callStack_.size() >= kMaxCallDepth)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("CALL 嵌套层级过深（上限 %1）").arg(kMaxCallDepth);
        }
        return false;
    }

    CallReturnFrame frame;
    frame.program = program_;
    frame.returnInstructionIndex = instructionIndex_ + 1;
    frame.callerProgramId = currentProgramId_;
    callStack_.append(frame);

    program_ = entry->program;
    currentProgramId_ = instruction.calledProgramId;
    instructionIndex_ = 0;
    elapsedMs_ = 0;
    instructionStartTcpInBase_ = resolveInstructionStartTcpInBase(0);
    activeTrajectory_ = RobotProgramTrajectory{};

    emit instructionIndexChanged(instructionIndex_);
    emit simulationProgramFocusChanged(currentProgramId_);
    emit statusMessage(QStringLiteral("CALL → %1").arg(entry->name));

    QString prepareError;
        if (!prepareCurrentInstruction(&prepareError))
        {
            if (errorMessage)
            {
                *errorMessage = prepareError.isEmpty()
                    ? QStringLiteral("CALL 进入程序 %1 后首条指令规划失败").arg(entry->name)
                    : prepareError;
            }
            if (!callStack_.isEmpty())
            {
                const CallReturnFrame restore = callStack_.takeLast();
                program_ = restore.program;
                currentProgramId_ = restore.callerProgramId;
                instructionIndex_ = restore.returnInstructionIndex - 1;
                emit simulationProgramFocusChanged(currentProgramId_);
            }
            return false;
        }
    return true;
}

bool RobotProgramSimulator::returnFromCalledProgram(QString* errorMessage)
{
    if (callStack_.isEmpty())
    {
        return false;
    }

    const CallReturnFrame frame = callStack_.takeLast();
    program_ = frame.program;
    currentProgramId_ = frame.callerProgramId;
    instructionIndex_ = frame.returnInstructionIndex;
    elapsedMs_ = 0;
    instructionStartTcpInBase_ = resolveInstructionStartTcpInBase(instructionIndex_);
    activeTrajectory_ = RobotProgramTrajectory{};

    emit instructionIndexChanged(instructionIndex_);
    emit simulationProgramFocusChanged(currentProgramId_);
    emit statusMessage(QStringLiteral("CALL 返回"));

    if (instructionIndex_ >= program_.instructionCount())
    {
        return finishOrReturnFromCall();
    }

    QString prepareError;
    if (!prepareCurrentInstruction(&prepareError))
    {
        if (errorMessage)
        {
            *errorMessage = prepareError.isEmpty()
                ? QStringLiteral("CALL 返回后第 %1 条指令规划失败").arg(instructionIndex_ + 1)
                : prepareError;
        }
        return false;
    }
    return true;
}

bool RobotProgramSimulator::finishOrReturnFromCall()
{
    if (!callStack_.isEmpty())
    {
        QString error;
        if (!returnFromCalledProgram(&error))
        {
            failPlayback(error.isEmpty() ? QStringLiteral("CALL 返回失败") : error);
            return false;
        }
        return true;
    }

    pause();
    emit playbackFinished();
    emit statusMessage(QStringLiteral("程序仿真完成"));
    return true;
}

bool RobotProgramSimulator::verifyP2pTcpGoal(
    const RobotMotionInstruction& instruction,
    const std::vector<double>& qGoal,
    QString* errorMessage) const
{
    if (!instruction.targetInUserFrame || !arm_ || !arm_->robWorkModel())
    {
        return true;
    }

    const RobotArmFrameEntry* toolFrame = RobotArmFrameKinematics::resolveMotionToolFrameEntry(
        frameSet_,
        frameContext_,
        instruction.toolFrameEntryId);
    if (!toolFrame)
    {
        return true;
    }

    const RobotArmFrameEntry* userFrame = RobotArmFrameKinematics::resolveUserFrameEntry(
        frameSet_,
        frameContext_,
        instruction.userFrameEntryId);
    if (!userFrame)
    {
        return true;
    }

    const Pose6d goalTcp = RobotArmFrameKinematics::tcpInUserFrameToTcpInBase(
        instruction.target,
        *userFrame);
    const RobotRobWorkFkResult fk = arm_->robWorkModel()->forwardKinematics(qGoal);
    const Pose6d actualTcp =
        RobotArmFrameKinematics::toolTcpPoseInBase(fk.endEffector.toPose(), *toolFrame);

    constexpr double kPosTolM = 0.005;
    const double dx = actualTcp.x - goalTcp.x;
    const double dy = actualTcp.y - goalTcp.y;
    const double dz = actualTcp.z - goalTcp.z;
    if ((dx * dx + dy * dy + dz * dz) > kPosTolM * kPosTolM)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral(
                "P2P 终点 TCP 与指令偏差过大（>5 mm），请检查 UF/UT 偏置或 IK 解");
        }
        return false;
    }
    return true;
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
    if (instruction.type == RobotMotionInstructionType::Call)
    {
        return true;
    }

    if (instruction.type == RobotMotionInstructionType::SetUserFrame ||
        instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        if (!frameContext_.applyInstruction(instruction, frameSet_))
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("无效的坐标系引用：%1").arg(instruction.frameEntryId);
            }
            return false;
        }
        const RobotArmFrameEntry* entry = instruction.type == RobotMotionInstructionType::SetUserFrame
            ? frameContext_.activeUserFrame(frameSet_)
            : frameContext_.activeToolFrame(frameSet_);
        emit statusMessage(
            QStringLiteral("执行 %1 → %2")
                .arg(robotMotionInstructionTypeLabel(instruction.type),
                     entry ? entry->name : instruction.frameEntryId));
        return true;
    }

    if (robotInstructionIsLogic(instruction.type))
    {
        switch (instruction.type)
        {
        case RobotMotionInstructionType::Wait:
            if (instruction.waitMode == RobotWaitMode::IoSignal)
            {
                emit statusMessage(QStringLiteral("执行 Wait IO: %1=%2")
                    .arg(instruction.actionSignal.isEmpty()
                        ? QStringLiteral("(未指定)")
                        : instruction.actionSignal)
                    .arg(instruction.actionValue));
            }
            else if (instruction.waitMode == RobotWaitMode::RegisterEqual)
            {
                emit statusMessage(QStringLiteral("执行 Wait %1 == %2")
                    .arg(instruction.actionSignal.isEmpty()
                        ? QStringLiteral("(未指定)")
                        : instruction.actionSignal)
                    .arg(instruction.actionValue));
            }
            else
            {
                emit statusMessage(QStringLiteral("执行 Wait (%1 ms)")
                    .arg(std::max(100, instruction.durationMs)));
            }
            break;
        case RobotMotionInstructionType::On:
            emit statusMessage(QStringLiteral("执行 On: %1")
                .arg(instruction.actionSignal.isEmpty()
                    ? QStringLiteral("(未指定信号)")
                    : instruction.actionSignal));
            if (logicIoHandler_)
            {
                logicIoHandler_(instruction.type, instruction);
            }
            break;
        case RobotMotionInstructionType::Off:
            emit statusMessage(QStringLiteral("执行 Off: %1")
                .arg(instruction.actionSignal.isEmpty()
                    ? QStringLiteral("(未指定信号)")
                    : instruction.actionSignal));
            if (logicIoHandler_)
            {
                logicIoHandler_(instruction.type, instruction);
            }
            break;
        case RobotMotionInstructionType::Set:
            emit statusMessage(QStringLiteral("执行 Set: %1 = %2")
                .arg(instruction.actionSignal.isEmpty()
                    ? QStringLiteral("(未指定信号)")
                    : instruction.actionSignal)
                .arg(instruction.actionValue));
            if (logicIoHandler_)
            {
                logicIoHandler_(instruction.type, instruction);
            }
            break;
        default:
            break;
        }
        return true;
    }

    auto model = arm_->robWorkModel();
    const double durationSec = std::max(0.1, instruction.durationMs / 1000.0);
    const std::vector<double> qStart = arm_->jointValues();
    RobotRobWorkQTrajectory planned;

    const RobotArmFrameEntry* userFrame = nullptr;
    const RobotArmFrameEntry* toolFrame = nullptr;
    if (instruction.targetInUserFrame)
    {
        userFrame = RobotArmFrameKinematics::resolveUserFrameEntry(
            frameSet_,
            frameContext_,
            instruction.userFrameEntryId);
        toolFrame = RobotArmFrameKinematics::resolveMotionToolFrameEntry(
            frameSet_,
            frameContext_,
            instruction.toolFrameEntryId);
        if (!userFrame || !toolFrame)
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral(
                    "无法解析用户/工具坐标系，无法按 TCP 规划路径");
            }
            return false;
        }
    }

    const Pose6d flangeGoal = resolveFlangeGoalPose(instruction, instruction.target);
    const RobotTransform3d goalTend = RobotTransform3d::fromPose(flangeGoal);

    auto resolveCartesianStartTcp = [&](const RobotArmFrameEntry* toolFrame) -> Pose6d {
        const Pose6d startTcp = resolveInstructionStartTcpInBase(instructionIndex_);
        if (!toolFrame || !arm_)
        {
            instructionStartTcpInBase_ = startTcp;
            return instructionStartTcpInBase_;
        }
        const Pose6d currentTcp = RobotArmFrameKinematics::toolTcpPoseInBase(
            arm_->endEffectorPose(),
            *toolFrame);
        instructionStartTcpInBase_ =
            posesNearlyEqual(startTcp, currentTcp, 0.02) ? currentTcp : startTcp;
        return instructionStartTcpInBase_;
    };

    auto resolveCartesianStartFlange = [&]() -> RobotTransform3d {
        const Pose6d currentFlange = arm_->endEffectorPose();
        const Pose6d startFlange = resolveInstructionStartFlangeInBase(instructionIndex_);
        const Pose6d resolvedStart =
            posesNearlyEqual(startFlange, currentFlange, 0.02) ? currentFlange : startFlange;
        return RobotTransform3d::fromPose(resolvedStart);
    };

    switch (instruction.type)
    {
    case RobotMotionInstructionType::P2P:
    {
        std::vector<double> qGoal;
        if (!model->inverseKinematics(goalTend, qStart, qGoal, errorMessage))
        {
            return false;
        }
        if (!model->planP2P(qStart, qGoal, durationSec, planned, errorMessage))
        {
            return false;
        }
        if (!verifyP2pTcpGoal(instruction, qGoal, errorMessage))
        {
            return false;
        }
        break;
    }
    case RobotMotionInstructionType::Linear:
    {
        if (instruction.targetInUserFrame)
        {
            const Pose6d startTcp = resolveCartesianStartTcp(toolFrame);
            const Pose6d goalTcp = RobotArmFrameKinematics::motionInstructionToTcpInBase(
                instruction,
                instruction.target,
                frameSet_,
                frameContext_);
            const RobotTransform3d toolTransform =
                RobotTransform3d::fromPose(toolFrame->poseInFlange);
            if (!model->planLinearTcp(
                    RobotTransform3d::fromPose(startTcp),
                    RobotTransform3d::fromPose(goalTcp),
                    toolTransform,
                    qStart,
                    durationSec,
                    planned,
                    errorMessage))
            {
                return false;
            }
            break;
        }
        if (!model->planLinear(
                resolveCartesianStartFlange(),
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
        if (instruction.targetInUserFrame)
        {
            const Pose6d startTcp = resolveCartesianStartTcp(toolFrame);
            const Pose6d viaTcp = RobotArmFrameKinematics::motionInstructionToTcpInBase(
                instruction,
                instruction.via,
                frameSet_,
                frameContext_);
            const Pose6d goalTcp = RobotArmFrameKinematics::motionInstructionToTcpInBase(
                instruction,
                instruction.target,
                frameSet_,
                frameContext_);
            if (posesNearlyEqual(startTcp, viaTcp) || posesNearlyEqual(viaTcp, goalTcp))
            {
                if (errorMessage)
                {
                    *errorMessage = QStringLiteral(
                        "Circular 退化：中间点不能与起点或终点重合，请调整中间点");
                }
                return false;
            }
            const RobotTransform3d toolTransform =
                RobotTransform3d::fromPose(toolFrame->poseInFlange);
            if (!model->planCircularTcp(
                    RobotTransform3d::fromPose(startTcp),
                    RobotTransform3d::fromPose(viaTcp),
                    RobotTransform3d::fromPose(goalTcp),
                    toolTransform,
                    qStart,
                    durationSec,
                    planned,
                    errorMessage))
            {
                return false;
            }
            break;
        }
        const RobotTransform3d startTend = resolveCartesianStartFlange();
        const Pose6d viaFlange = resolveFlangeGoalPose(instruction, instruction.via);
        if (posesNearlyEqual(startTend.toPose(), viaFlange) ||
            posesNearlyEqual(viaFlange, flangeGoal))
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
                RobotTransform3d::fromPose(viaFlange),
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
    instructionStartTcpInBase_ = resolveInstructionStartTcpInBase(instructionIndex_);
    emit instructionIndexChanged(instructionIndex_);

    if (!playing_ || instructionIndex_ >= program_.instructionCount())
    {
        finishOrReturnFromCall();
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
        finishOrReturnFromCall();
        return;
    }

    const RobotMotionInstruction& instruction = program_.instructions()[instructionIndex_];

    if (instruction.type == RobotMotionInstructionType::Call)
    {
        QString error;
        if (!enterCalledProgram(instruction, &error))
        {
            failPlayback(error.isEmpty() ? QStringLiteral("CALL 执行失败") : error);
        }
        return;
    }

    const bool waitHasTimeout = instruction.type != RobotMotionInstructionType::Wait ||
        instruction.waitMode == RobotWaitMode::Time ||
        instruction.durationMs > 0;
    const int durationMs = instruction.type == RobotMotionInstructionType::Wait &&
            instruction.waitMode != RobotWaitMode::Time &&
            instruction.durationMs <= 0
        ? 0
        : std::max(100, instruction.durationMs);
    elapsedMs_ += static_cast<int>(timer_.interval() * playbackSpeed_);

    if (robotInstructionIsLogic(instruction.type))
    {
        emitCurrentState();
        if (instruction.type == RobotMotionInstructionType::Wait &&
            logicIoHandler_ &&
            logicIoHandler_(instruction.type, instruction))
        {
            if (instructionIndex_ + 1 >= program_.instructionCount())
            {
                finishOrReturnFromCall();
                return;
            }
            advanceInstruction();
            return;
        }
        if (waitHasTimeout && durationMs > 0 && elapsedMs_ >= durationMs)
        {
            if (instructionIndex_ + 1 >= program_.instructionCount())
            {
                finishOrReturnFromCall();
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
            finishOrReturnFromCall();
            return;
        }
        advanceInstruction();
    }
}

void RobotProgramSimulator::emitCurrentState()
{
    emit armUpdated();
}
