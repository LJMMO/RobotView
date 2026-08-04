#ifndef _ROBOTKINEMATICS_ROBOT_PROGRAM_H_
#define _ROBOTKINEMATICS_ROBOT_PROGRAM_H_
#include "RobotExport.h"

#include "simulation/RobotMotionInstruction.h"

#include <QVector>

class ROBOTKINEMATICS_API RobotRobotProgram
{
public:
    const QVector<RobotMotionInstruction>& instructions() const { return instructions_; }
    QVector<RobotMotionInstruction>& instructions() { return instructions_; }

    void clear();
    void addInstruction(const RobotMotionInstruction& instruction);
    bool removeInstruction(int index);
    int instructionCount() const { return instructions_.size(); }

private:
    QVector<RobotMotionInstruction> instructions_;
};

#endif // _ROBOTKINEMATICS_ROBOT_PROGRAM_H_
