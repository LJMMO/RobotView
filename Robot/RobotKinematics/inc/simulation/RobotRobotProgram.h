#ifndef _ROBOTKINEMATICS_ROBOT_PROGRAM_H_
#define _ROBOTKINEMATICS_ROBOT_PROGRAM_H_
#include "RobotExport.h"

#include "simulation/RobotProgramNode.h"

#include <functional>

#include <QVector>

class ROBOTKINEMATICS_API RobotRobotProgram
{
public:
    RobotRobotProgram() = default;
    RobotRobotProgram(const RobotRobotProgram& other);
    RobotRobotProgram& operator=(const RobotRobotProgram& other);

    const QVector<RobotProgramNode>& roots() const { return roots_; }
    QVector<RobotProgramNode>& roots();

    void clear();
    void addRootNode(RobotProgramNode node);
    void addInstruction(const RobotMotionInstruction& instruction);
    void addGroup(const QString& name);

    bool removeAtPath(const QVector<int>& path);
    bool insertNode(const QVector<int>& parentPath, int index, RobotProgramNode node);
    bool moveNode(const QVector<int>& fromPath, const QVector<int>& toParentPath, int toIndex);

    RobotProgramNode* nodeAt(const QVector<int>& path);
    const RobotProgramNode* nodeAt(const QVector<int>& path) const;

    static QVector<int> pathFromString(const QString& text);
    static QString pathToString(const QVector<int>& path);

    int instructionCount() const;
    const QVector<RobotMotionInstruction>& instructions() const;
    bool removeInstruction(int flatIndex);
    QVector<int> flatIndexToPath(int flatIndex) const;
    int pathToFlatIndex(const QVector<int>& path) const;

    void importFlatInstructions(const QVector<RobotMotionInstruction>& flat);

    bool mutateInstructionAtFlatIndex(
        int flatIndex,
        const std::function<void(RobotMotionInstruction&)>& mutator);
    void forEachInstructionNode(
        const std::function<void(RobotMotionInstruction&, const QVector<int>&)>& visitor);
    void forEachInstructionNode(
        const std::function<void(const RobotMotionInstruction&, const QVector<int>&)>& visitor) const;
    void forEachNode(
        const std::function<void(RobotProgramNode&, const QVector<int>&)>& visitor);

private:
    QVector<RobotProgramNode>* containerForParent(const QVector<int>& parentPath);
    const QVector<RobotProgramNode>* containerForParent(const QVector<int>& parentPath) const;
    void invalidateFlatCache() const;
    void rebuildFlatCache() const;

    QVector<RobotProgramNode> roots_;
    mutable QVector<RobotMotionInstruction> flatCache_;
    mutable QVector<QVector<int>> flatPaths_;
    mutable bool flatDirty_ = true;
};

#endif // _ROBOTKINEMATICS_ROBOT_PROGRAM_H_
