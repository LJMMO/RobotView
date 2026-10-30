#ifndef _ROBOTAPPLICATIONSERVICES_PROGRAM_MUTATION_H_
#define _ROBOTAPPLICATIONSERVICES_PROGRAM_MUTATION_H_
#include "RobotExport.h"

#include "simulation/RobotMotionInstruction.h"
#include "simulation/RobotRobotProgram.h"

class ROBOTAPPLICATIONSERVICES_API RobotProgramMutation
{
public:
    static bool applyLogicInstructionEdit(
        RobotRobotProgram& program,
        int index,
        const RobotMotionInstruction& edited);

    static bool applyCallInstructionEdit(
        RobotRobotProgram& program,
        int index,
        const RobotMotionInstruction& edited);

    static bool applyFrameInstructionEdit(
        RobotRobotProgram& program,
        int index,
        const RobotMotionInstruction& edited);
};

#endif
