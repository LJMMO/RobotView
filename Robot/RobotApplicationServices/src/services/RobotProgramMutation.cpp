#include "services/RobotProgramMutation.h"

#include <algorithm>

bool RobotProgramMutation::applyLogicInstructionEdit(
    RobotRobotProgram& program,
    int index,
    const RobotMotionInstruction& edited)
{
    return program.mutateInstructionAtFlatIndex(index, [&](RobotMotionInstruction& instruction) {
        if (instruction.type != RobotMotionInstructionType::Wait &&
            instruction.type != RobotMotionInstructionType::On &&
            instruction.type != RobotMotionInstructionType::Off &&
            instruction.type != RobotMotionInstructionType::Set)
        {
            return;
        }
        if (instruction.type != edited.type)
        {
            return;
        }
        instruction.name = edited.name;
        instruction.waitMode = edited.waitMode;
        instruction.actionValue = edited.actionValue;
        instruction.actionSignal = edited.actionSignal;
        if (instruction.type == RobotMotionInstructionType::Wait &&
            instruction.waitMode != RobotWaitMode::Time)
        {
            instruction.durationMs = std::max(0, edited.durationMs);
        }
        else
        {
            instruction.durationMs = std::max(100, edited.durationMs);
        }
    });
}

bool RobotProgramMutation::applyCallInstructionEdit(
    RobotRobotProgram& program,
    int index,
    const RobotMotionInstruction& edited)
{
    return program.mutateInstructionAtFlatIndex(index, [&](RobotMotionInstruction& instruction) {
        if (instruction.type != RobotMotionInstructionType::Call ||
            edited.type != RobotMotionInstructionType::Call)
        {
            return;
        }
        instruction.name = edited.name;
        instruction.calledProgramId = edited.calledProgramId;
        instruction.durationMs = 0;
    });
}

bool RobotProgramMutation::applyFrameInstructionEdit(
    RobotRobotProgram& program,
    int index,
    const RobotMotionInstruction& edited)
{
    return program.mutateInstructionAtFlatIndex(index, [&](RobotMotionInstruction& instruction) {
        if (instruction.type != RobotMotionInstructionType::SetUserFrame &&
            instruction.type != RobotMotionInstructionType::SetToolFrame)
        {
            return;
        }
        if (edited.type != instruction.type)
        {
            return;
        }
        instruction.name = edited.name;
        instruction.frameEntryId = edited.frameEntryId;
        instruction.durationMs = std::max(100, edited.durationMs);
    });
}
