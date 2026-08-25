#ifndef _ROBOTKINEMATICS_PROGRAM_FRAME_CONTEXT_H_
#define _ROBOTKINEMATICS_PROGRAM_FRAME_CONTEXT_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"

class RobotRobotProgram;

struct ROBOTKINEMATICS_API RobotProgramFrameContext
{
    QString activeUserFrameId;
    QString activeToolFrameId;

    static RobotProgramFrameContext fromFrameSet(const RobotArmFrameSet& frameSet);

    /// 从 frameSet 当前激活 UF/UT 出发，回放 [0, instructionIndex) 的 SetUserFrame / SetToolFrame。
    static RobotProgramFrameContext fromProgramPrefix(
        const RobotRobotProgram& program,
        int instructionIndex,
        const RobotArmFrameSet& frameSet);

    bool applyInstruction(const RobotMotionInstruction& instruction, const RobotArmFrameSet& frameSet);

    const RobotArmFrameEntry* activeUserFrame(const RobotArmFrameSet& frameSet) const;
    const RobotArmFrameEntry* activeToolFrame(const RobotArmFrameSet& frameSet) const;
    const RobotArmFrameEntry* resolveActiveUserFrame(const RobotArmFrameSet& frameSet) const
    {
        return activeUserFrame(frameSet);
    }
    const RobotArmFrameEntry* resolveActiveToolFrame(const RobotArmFrameSet& frameSet) const
    {
        return activeToolFrame(frameSet);
    }
};

#endif // _ROBOTKINEMATICS_PROGRAM_FRAME_CONTEXT_H_
