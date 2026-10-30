#include "simulation/RobotArmFrameKinematics.h"

#include "core/RobotTransform3d.h"
#include "simulation/RobotProgramFrameContext.h"

Pose6d RobotArmFrameKinematics::toolTcpPoseInBase(
    const Pose6d& flangeInBase,
    const RobotArmFrameEntry& tool)
{
    const RobotTransform3d tBaseFlange = RobotTransform3d::fromPose(flangeInBase);
    const RobotTransform3d tFlangeTool = RobotTransform3d::fromPose(tool.poseInFlange);
    return (tBaseFlange * tFlangeTool).toPose();
}

Pose6d RobotArmFrameKinematics::tcpInUserFrameToFlangeInBase(
    const Pose6d& tcpInUserFrame,
    const RobotArmFrameEntry& userFrame,
    const RobotArmFrameEntry& toolFrame)
{
    const RobotTransform3d tBaseUf = RobotTransform3d::fromPose(userFrame.poseInWorld);
    const RobotTransform3d tUfTcp = RobotTransform3d::fromPose(tcpInUserFrame);
    const RobotTransform3d tFlangeTool = RobotTransform3d::fromPose(toolFrame.poseInFlange);
    const RobotTransform3d tBaseTcp = tBaseUf * tUfTcp;
    const RobotTransform3d tBaseFlange = tBaseTcp * tFlangeTool.inverse();
    return tBaseFlange.toPose();
}

Pose6d RobotArmFrameKinematics::flangeInBaseToTcpInUserFrame(
    const Pose6d& flangeInBase,
    const RobotArmFrameEntry& userFrame,
    const RobotArmFrameEntry& toolFrame)
{
    const Pose6d tcpInBase = toolTcpPoseInBase(flangeInBase, toolFrame);
    return tcpInBaseToTcpInUserFrame(tcpInBase, userFrame);
}

Pose6d RobotArmFrameKinematics::tcpInBaseToTcpInUserFrame(
    const Pose6d& tcpInBase,
    const RobotArmFrameEntry& userFrame)
{
    const RobotTransform3d tBaseUf = RobotTransform3d::fromPose(userFrame.poseInWorld);
    const RobotTransform3d tBaseTcp = RobotTransform3d::fromPose(tcpInBase);
    return (tBaseUf.inverse() * tBaseTcp).toPose();
}

Pose6d RobotArmFrameKinematics::tcpInUserFrameToTcpInBase(
    const Pose6d& tcpInUserFrame,
    const RobotArmFrameEntry& userFrame)
{
    const RobotTransform3d tBaseUf = RobotTransform3d::fromPose(userFrame.poseInWorld);
    const RobotTransform3d tUfTcp = RobotTransform3d::fromPose(tcpInUserFrame);
    return (tBaseUf * tUfTcp).toPose();
}

Pose6d RobotArmFrameKinematics::frameAxisPoseInBase(
    const RobotArmFrameEntry& entry,
    const Pose6d& flangeInBase)
{
    if (entry.kind == RobotArmFrameKind::Tool)
    {
        return toolTcpPoseInBase(flangeInBase, entry);
    }
    return entry.poseInWorld;
}

Pose6d RobotArmFrameKinematics::migrateToolPoseWorldToFlange(
    const Pose6d& toolPoseInWorld,
    const Pose6d& flangeInBase)
{
    const RobotTransform3d tBaseFlange = RobotTransform3d::fromPose(flangeInBase);
    const RobotTransform3d tWorldTool = RobotTransform3d::fromPose(toolPoseInWorld);
    return (tBaseFlange.inverse() * tWorldTool).toPose();
}

bool RobotArmFrameKinematics::isDefaultToolFrame(const RobotArmFrameEntry& entry)
{
    return entry.kind == RobotArmFrameKind::Tool &&
           entry.id == RobotArmFrameSet::defaultToolFrameId();
}

bool RobotArmFrameKinematics::isToolPoseEditable(const RobotArmFrameEntry& entry)
{
    return entry.kind == RobotArmFrameKind::Tool && !isDefaultToolFrame(entry);
}

Pose6d RobotArmFrameKinematics::tcpInBaseToFlangeInBase(
    const Pose6d& tcpInBase,
    const RobotArmFrameEntry& toolFrame)
{
    const RobotTransform3d tBaseTcp = RobotTransform3d::fromPose(tcpInBase);
    const RobotTransform3d tFlangeTool = RobotTransform3d::fromPose(toolFrame.poseInFlange);
    return (tBaseTcp * tFlangeTool.inverse()).toPose();
}

const RobotArmFrameEntry* RobotArmFrameKinematics::activeToolEntry(const RobotArmFrameSet& frameSet)
{
    return frameSet.findEntry(frameSet.activeToolFrameId());
}

Pose6d RobotArmFrameKinematics::activeToolTcpInBase(
    const Pose6d& flangeInBase,
    const RobotArmFrameSet& frameSet)
{
    const RobotArmFrameEntry* tool = activeToolEntry(frameSet);
    if (!tool)
    {
        return flangeInBase;
    }
    return toolTcpPoseInBase(flangeInBase, *tool);
}

const RobotArmFrameEntry* RobotArmFrameKinematics::resolveUserFrameEntry(
    const RobotArmFrameSet& frameSet,
    const RobotProgramFrameContext& context,
    const QString& entryId)
{
    if (!entryId.isEmpty())
    {
        if (const RobotArmFrameEntry* bound = frameSet.findEntry(entryId))
        {
            return bound;
        }
    }

    if (const RobotArmFrameEntry* contextual = context.resolveActiveUserFrame(frameSet))
    {
        return contextual;
    }

    return frameSet.findEntry(RobotArmFrameSet::defaultUserFrameId());
}

const RobotArmFrameEntry* RobotArmFrameKinematics::resolveToolFrameEntry(
    const RobotArmFrameSet& frameSet,
    const RobotProgramFrameContext& context,
    const QString& entryId)
{
    if (!entryId.isEmpty())
    {
        return frameSet.findEntry(entryId);
    }
    return context.resolveActiveToolFrame(frameSet);
}

const RobotArmFrameEntry* RobotArmFrameKinematics::resolveMotionToolFrameEntry(
    const RobotArmFrameSet& frameSet,
    const RobotProgramFrameContext& context,
    const QString& toolFrameEntryId)
{
    if (!toolFrameEntryId.isEmpty())
    {
        if (const RobotArmFrameEntry* bound = frameSet.findEntry(toolFrameEntryId))
        {
            return bound;
        }
    }

    if (const RobotArmFrameEntry* contextTool = context.resolveActiveToolFrame(frameSet))
    {
        if (!isDefaultToolFrame(*contextTool))
        {
            return contextTool;
        }
    }

    if (const RobotArmFrameEntry* activeTool = frameSet.findEntry(frameSet.activeToolFrameId()))
    {
        if (!isDefaultToolFrame(*activeTool))
        {
            return activeTool;
        }
    }

    if (const RobotArmFrameEntry* defaultTool = frameSet.findEntry(RobotArmFrameSet::defaultToolFrameId()))
    {
        return defaultTool;
    }

    return resolveToolFrameEntry(frameSet, context, toolFrameEntryId);
}

Pose6d RobotArmFrameKinematics::motionTargetToTcpInBase(
    const Pose6d& storedPose,
    bool inUserFrame,
    const RobotArmFrameSet& frameSet,
    const RobotProgramFrameContext& context,
    const QString& userFrameEntryId)
{
    if (!inUserFrame)
    {
        return storedPose;
    }
    const RobotArmFrameEntry* userFrame = resolveUserFrameEntry(frameSet, context, userFrameEntryId);
    if (!userFrame)
    {
        return storedPose;
    }
    return tcpInUserFrameToTcpInBase(storedPose, *userFrame);
}

Pose6d RobotArmFrameKinematics::motionTargetToFlangeInBase(
    const Pose6d& storedPose,
    bool inUserFrame,
    const RobotArmFrameSet& frameSet,
    const RobotProgramFrameContext& context,
    const QString& userFrameEntryId,
    const QString& toolFrameEntryId)
{
    if (!inUserFrame)
    {
        return storedPose;
    }
    const RobotArmFrameEntry* userFrame = resolveUserFrameEntry(frameSet, context, userFrameEntryId);
    const RobotArmFrameEntry* toolFrame =
        resolveMotionToolFrameEntry(frameSet, context, toolFrameEntryId);
    if (!userFrame || !toolFrame)
    {
        return storedPose;
    }
    return tcpInUserFrameToFlangeInBase(storedPose, *userFrame, *toolFrame);
}

Pose6d RobotArmFrameKinematics::motionInstructionToFlangeInBase(
    const RobotMotionInstruction& instruction,
    const Pose6d& storedPose,
    const RobotArmFrameSet& frameSet,
    const RobotProgramFrameContext& context)
{
    return motionTargetToFlangeInBase(
        storedPose,
        instruction.targetInUserFrame,
        frameSet,
        context,
        instruction.userFrameEntryId,
        instruction.toolFrameEntryId);
}

Pose6d RobotArmFrameKinematics::motionInstructionToFlangeInBase(
    const RobotMotionInstruction& instruction,
    const Pose6d& storedPose,
    const RobotArmFrameSet& frameSet)
{
    return motionInstructionToFlangeInBase(
        instruction,
        storedPose,
        frameSet,
        RobotProgramFrameContext::fromFrameSet(frameSet));
}

Pose6d RobotArmFrameKinematics::motionInstructionToTcpInBase(
    const RobotMotionInstruction& instruction,
    const Pose6d& storedPose,
    const RobotArmFrameSet& frameSet,
    const RobotProgramFrameContext& context)
{
    return motionTargetToTcpInBase(
        storedPose,
        instruction.targetInUserFrame,
        frameSet,
        context,
        instruction.userFrameEntryId);
}

Pose6d RobotArmFrameKinematics::motionInstructionToTcpInBase(
    const RobotMotionInstruction& instruction,
    const Pose6d& storedPose,
    const RobotArmFrameSet& frameSet)
{
    return motionInstructionToTcpInBase(
        instruction,
        storedPose,
        frameSet,
        RobotProgramFrameContext::fromFrameSet(frameSet));
}
