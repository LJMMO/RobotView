#include "export/RobotProgramKinematicsResolver.h"

#include "core/RobotTransform3d.h"
#include "device/RobotArmDevice.h"
#include "simulation/RobotArmFrameKinematics.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstructionType.h"

#include <QtGlobal>

namespace
{
constexpr double kMetersToMm = 1000.0;
}

RobotProgramKinematicsResolver::RobotProgramKinematicsResolver(
    std::shared_ptr<RobotArmDevice> arm,
    const RobotArmFrameSet& frameSet)
    : arm_(std::move(arm))
    , frameSet_(frameSet)
    , frameContext_(RobotProgramFrameContext::fromFrameSet(frameSet_))
{
}

void RobotProgramKinematicsResolver::resetFrameContext()
{
    frameContext_ = RobotProgramFrameContext::fromFrameSet(frameSet_);
}

bool RobotProgramKinematicsResolver::applyFrameInstruction(const RobotMotionInstruction& instruction)
{
    if (instruction.type != RobotMotionInstructionType::SetUserFrame &&
        instruction.type != RobotMotionInstructionType::SetToolFrame)
    {
        return true;
    }
    return frameContext_.applyInstruction(instruction, frameSet_);
}

RobotExportPose RobotProgramKinematicsResolver::poseToExportPose(const Pose6d& poseMeters)
{
    RobotExportPose exportPose;
    exportPose.xMm = poseMeters.x * kMetersToMm;
    exportPose.yMm = poseMeters.y * kMetersToMm;
    exportPose.zMm = poseMeters.z * kMetersToMm;
    exportPose.wDeg = poseMeters.rx;
    exportPose.pDeg = poseMeters.ry;
    exportPose.rDeg = poseMeters.rz;
    return exportPose;
}

bool RobotProgramKinematicsResolver::resolvePose(
    const Pose6d& poseMeters,
    QVector<double>* jointsDeg,
    QString* errorMessage) const
{
    if (!arm_)
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"机械臂设备无效，无法求逆解。");
        }
        return false;
    }

    QString ikError;
    if (!arm_->computeInverseKinematics(RobotTransform3d::fromPose(poseMeters), &ikError))
    {
        if (errorMessage)
        {
            *errorMessage = ikError.isEmpty() ? QString::fromUtf8(u8"逆解失败") : ikError;
        }
        return false;
    }

    if (!jointsDeg)
    {
        return true;
    }

    jointsDeg->clear();
    for (double value : arm_->jointValues())
    {
        jointsDeg->push_back(MathUtils::radToDeg(value));
    }
    return true;
}

bool RobotProgramKinematicsResolver::resolveInstruction(
    const RobotMotionInstruction& instruction,
    RobotExportInstruction* exportInstruction,
    QString* errorMessage) const
{
    if (!exportInstruction)
    {
        return false;
    }

    switch (instruction.type)
    {
    case RobotMotionInstructionType::P2P:
        exportInstruction->op = QStringLiteral("MoveJ");
        exportInstruction->pose = poseToExportPose(instruction.target);
        return resolvePose(
            RobotArmFrameKinematics::motionInstructionToFlangeInBase(
                instruction,
                instruction.target,
                frameSet_,
                frameContext_),
            &exportInstruction->jointsDeg,
            errorMessage);
    case RobotMotionInstructionType::Linear:
        exportInstruction->op = QStringLiteral("MoveL");
        exportInstruction->pose = poseToExportPose(instruction.target);
        return resolvePose(
            RobotArmFrameKinematics::motionInstructionToFlangeInBase(
                instruction,
                instruction.target,
                frameSet_,
                frameContext_),
            &exportInstruction->jointsDeg,
            errorMessage);
    case RobotMotionInstructionType::Circular:
        exportInstruction->op = QStringLiteral("MoveC");
        exportInstruction->viaPose = poseToExportPose(instruction.via);
        exportInstruction->pose = poseToExportPose(instruction.target);
        if (!resolvePose(
                RobotArmFrameKinematics::motionInstructionToFlangeInBase(
                    instruction,
                    instruction.via,
                    frameSet_,
                    frameContext_),
                &exportInstruction->viaJointsDeg,
                errorMessage))
        {
            return false;
        }
        return resolvePose(
            RobotArmFrameKinematics::motionInstructionToFlangeInBase(
                instruction,
                instruction.target,
                frameSet_,
                frameContext_),
            &exportInstruction->jointsDeg,
            errorMessage);
    case RobotMotionInstructionType::Wait:
        if (instruction.waitMode == RobotWaitMode::IoSignal)
        {
            exportInstruction->op = QStringLiteral("WaitDI");
            exportInstruction->signal = instruction.actionSignal;
            exportInstruction->signalValue = instruction.actionValue != 0 ? 1 : 0;
            exportInstruction->timeMs = qMax(0, instruction.durationMs);
        }
        else if (instruction.waitMode == RobotWaitMode::RegisterEqual)
        {
            exportInstruction->op = QStringLiteral("WaitGO");
            exportInstruction->signal = instruction.actionSignal;
            exportInstruction->signalValue = instruction.actionValue;
            exportInstruction->timeMs = qMax(0, instruction.durationMs);
        }
        else
        {
            exportInstruction->op = QStringLiteral("Pause");
            exportInstruction->timeMs = qMax(100, instruction.durationMs);
        }
        return true;
    case RobotMotionInstructionType::On:
        exportInstruction->op = QStringLiteral("SetDO");
        exportInstruction->signal = instruction.actionSignal;
        exportInstruction->signalValue = 1;
        return true;
    case RobotMotionInstructionType::Off:
        exportInstruction->op = QStringLiteral("SetDO");
        exportInstruction->signal = instruction.actionSignal;
        exportInstruction->signalValue = 0;
        return true;
    case RobotMotionInstructionType::Set:
        exportInstruction->op = QStringLiteral("SetGO");
        exportInstruction->signal = instruction.actionSignal;
        exportInstruction->signalValue = instruction.actionValue;
        return true;
    case RobotMotionInstructionType::Call:
        exportInstruction->op = QStringLiteral("Call");
        exportInstruction->calledProgramId = instruction.calledProgramId;
        exportInstruction->calledProgramName = instruction.calledProgramId;
        return true;
    case RobotMotionInstructionType::SetUserFrame:
    {
        const RobotArmFrameEntry* entry = frameSet_.findEntry(instruction.frameEntryId);
        if (!entry)
        {
            if (errorMessage)
            {
                *errorMessage = QString::fromUtf8(u8"用户坐标系不存在：%1").arg(instruction.frameEntryId);
            }
            return false;
        }
        exportInstruction->op = QStringLiteral("SetFrame");
        exportInstruction->frameId = entry->controllerIndex;
        exportInstruction->frameName = entry->name;
        exportInstruction->framePose = poseToExportPose(entry->poseInWorld);
        return true;
    }
    case RobotMotionInstructionType::SetToolFrame:
    {
        const RobotArmFrameEntry* entry = frameSet_.findEntry(instruction.frameEntryId);
        if (!entry)
        {
            if (errorMessage)
            {
                *errorMessage = QString::fromUtf8(u8"工具坐标系不存在：%1").arg(instruction.frameEntryId);
            }
            return false;
        }
        exportInstruction->op = QStringLiteral("SetTool");
        exportInstruction->toolId = entry->controllerIndex;
        exportInstruction->toolName = entry->name;
        exportInstruction->toolPose = poseToExportPose(entry->poseInFlange);
        return true;
    }
    default:
        if (errorMessage)
        {
            *errorMessage = QString::fromUtf8(u8"暂不支持的指令类型：%1")
                                .arg(robotMotionInstructionTypeLabel(instruction.type));
        }
        return false;
    }
}
