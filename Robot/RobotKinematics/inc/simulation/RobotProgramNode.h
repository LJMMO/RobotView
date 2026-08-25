#ifndef _ROBOTKINEMATICS_PROGRAM_NODE_H_
#define _ROBOTKINEMATICS_PROGRAM_NODE_H_
#include "RobotExport.h"

#include "simulation/RobotMotionInstruction.h"

#include <QString>
#include <QVector>

/// 程序树节点：可嵌套的分组，或单条运动/逻辑/通用指令。
struct ROBOTKINEMATICS_API RobotProgramNode
{
    enum class Kind
    {
        Instruction = 0,
        Group = 1,
    };

    Kind kind = Kind::Instruction;
    RobotMotionInstruction instruction;
    QString groupName;
    QVector<RobotProgramNode> children;

    bool isGroup() const { return kind == Kind::Group; }
    bool isInstruction() const { return kind == Kind::Instruction; }

    static RobotProgramNode makeInstruction(const RobotMotionInstruction& value);
    static RobotProgramNode makeGroup(const QString& name);
};

#endif // _ROBOTKINEMATICS_PROGRAM_NODE_H_
