#include "simulation/RobotProgramNode.h"

RobotProgramNode RobotProgramNode::makeInstruction(const RobotMotionInstruction& value)
{
    RobotProgramNode node;
    node.kind = Kind::Instruction;
    node.instruction = value;
    return node;
}

RobotProgramNode RobotProgramNode::makeGroup(const QString& name)
{
    RobotProgramNode node;
    node.kind = Kind::Group;
    node.groupName = name;
    return node;
}
