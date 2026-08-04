#include "simulation/RobotRobotProgram.h"

void RobotRobotProgram::clear()
{
    instructions_.clear();
}

void RobotRobotProgram::addInstruction(const RobotMotionInstruction& instruction)
{
    instructions_.push_back(instruction);
}

bool RobotRobotProgram::removeInstruction(int index)
{
    if (index < 0 || index >= instructions_.size())
    {
        return false;
    }
    instructions_.removeAt(index);
    return true;
}
