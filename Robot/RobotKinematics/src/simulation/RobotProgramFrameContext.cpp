#include "simulation/RobotProgramFrameContext.h"

#include "simulation/RobotMotionInstructionType.h"
#include "simulation/RobotRobotProgram.h"

#include <algorithm>

RobotProgramFrameContext RobotProgramFrameContext::fromFrameSet(const RobotArmFrameSet& frameSet)
{
    RobotProgramFrameContext context;
    context.activeUserFrameId = frameSet.activeUserFrameId();
    context.activeToolFrameId = frameSet.activeToolFrameId();
    return context;
}

RobotProgramFrameContext RobotProgramFrameContext::fromProgramPrefix(
    const RobotRobotProgram& program,
    int instructionIndex,
    const RobotArmFrameSet& frameSet)
{
    RobotProgramFrameContext context = fromFrameSet(frameSet);
    const int count = program.instructionCount();
    const int endIndex = std::max(0, std::min(instructionIndex, count));
    const QVector<RobotMotionInstruction>& instructions = program.instructions();
    for (int index = 0; index < endIndex; ++index)
    {
        context.applyInstruction(instructions[index], frameSet);
    }
    return context;
}

bool RobotProgramFrameContext::applyInstruction(
    const RobotMotionInstruction& instruction,
    const RobotArmFrameSet& frameSet)
{
    if (instruction.type == RobotMotionInstructionType::SetUserFrame)
    {
        QString frameId = instruction.frameEntryId;
        if (frameId.isEmpty() || !frameSet.findEntry(frameId))
        {
            frameId = frameSet.activeUserFrameId();
        }
        const RobotArmFrameEntry* entry = frameSet.findEntry(frameId);
        if (!entry || entry->kind != RobotArmFrameKind::User)
        {
            return false;
        }
        activeUserFrameId = frameId;
        return true;
    }

    if (instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        QString frameId = instruction.frameEntryId;
        if (frameId.isEmpty() || !frameSet.findEntry(frameId))
        {
            frameId = frameSet.activeToolFrameId();
        }
        const RobotArmFrameEntry* entry = frameSet.findEntry(frameId);
        if (!entry || entry->kind != RobotArmFrameKind::Tool)
        {
            return false;
        }
        activeToolFrameId = frameId;
        return true;
    }

    return false;
}

const RobotArmFrameEntry* RobotProgramFrameContext::activeUserFrame(const RobotArmFrameSet& frameSet) const
{
    return frameSet.findEntry(activeUserFrameId);
}

const RobotArmFrameEntry* RobotProgramFrameContext::activeToolFrame(const RobotArmFrameSet& frameSet) const
{
    return frameSet.findEntry(activeToolFrameId);
}
