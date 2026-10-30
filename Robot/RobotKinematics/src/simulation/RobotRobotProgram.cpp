#include "simulation/RobotRobotProgram.h"

#include <functional>

#include <QStringList>

namespace
{
    bool isPrefixPath(const QVector<int>& prefix, const QVector<int>& path)
    {
        if (prefix.size() >= path.size())
        {
            return false;
        }
        for (int index = 0; index < prefix.size(); ++index)
        {
            if (prefix[index] != path[index])
            {
                return false;
            }
        }
        return true;
    }

    QVector<int> parentPathOf(const QVector<int>& path)
    {
        QVector<int> parent = path;
        if (!parent.isEmpty())
        {
            parent.removeLast();
        }
        return parent;
    }

    void adjustDropTargetAfterRemoval(
        const QVector<int>& removedPath,
        QVector<int>& targetParentPath,
        int& targetIndex)
    {
        if (removedPath.isEmpty())
        {
            return;
        }

        const QVector<int> removedParent = parentPathOf(removedPath);
        const int removedIndex = removedPath.last();

        if (removedParent == targetParentPath && removedIndex < targetIndex)
        {
            --targetIndex;
        }

        const int sharedLevels = qMin(removedPath.size(), targetParentPath.size());
        for (int level = 0; level < sharedLevels; ++level)
        {
            if (removedPath[level] < targetParentPath[level])
            {
                targetParentPath[level]--;
                break;
            }
            if (removedPath[level] > targetParentPath[level])
            {
                break;
            }
        }
    }

    void flattenRecursive(
        const QVector<RobotProgramNode>& nodes,
        const QVector<int>& parentPrefix,
        QVector<RobotMotionInstruction>& flat,
        QVector<QVector<int>>& paths)
    {
        for (int index = 0; index < nodes.size(); ++index)
        {
            const RobotProgramNode& node = nodes[index];
            QVector<int> path = parentPrefix;
            path.append(index);
            if (node.isGroup())
            {
                flattenRecursive(node.children, path, flat, paths);
                continue;
            }
            flat.append(node.instruction);
            paths.append(path);
        }
    }
}

QVector<RobotProgramNode>& RobotRobotProgram::roots()
{
    flatDirty_ = true;
    return roots_;
}

RobotRobotProgram::RobotRobotProgram(const RobotRobotProgram& other)
    : roots_(other.roots_)
    , flatDirty_(true)
{
}

RobotRobotProgram& RobotRobotProgram::operator=(const RobotRobotProgram& other)
{
    roots_ = other.roots_;
    flatDirty_ = true;
    return *this;
}

void RobotRobotProgram::clear()
{
    roots_.clear();
    flatDirty_ = true;
}

void RobotRobotProgram::addRootNode(RobotProgramNode node)
{
    roots_.append(std::move(node));
    flatDirty_ = true;
}

void RobotRobotProgram::addInstruction(const RobotMotionInstruction& instruction)
{
    addRootNode(RobotProgramNode::makeInstruction(instruction));
}

void RobotRobotProgram::addGroup(const QString& name)
{
    addRootNode(RobotProgramNode::makeGroup(name));
}

QVector<RobotProgramNode>* RobotRobotProgram::containerForParent(const QVector<int>& parentPath)
{
    if (parentPath.isEmpty())
    {
        return &roots_;
    }

    RobotProgramNode* parent = nodeAt(parentPath);
    if (!parent || !parent->isGroup())
    {
        return nullptr;
    }
    return &parent->children;
}

const QVector<RobotProgramNode>* RobotRobotProgram::containerForParent(const QVector<int>& parentPath) const
{
    if (parentPath.isEmpty())
    {
        return &roots_;
    }

    const RobotProgramNode* parent = nodeAt(parentPath);
    if (!parent || !parent->isGroup())
    {
        return nullptr;
    }
    return &parent->children;
}

RobotProgramNode* RobotRobotProgram::nodeAt(const QVector<int>& path)
{
    if (path.isEmpty())
    {
        return nullptr;
    }

    QVector<RobotProgramNode>* container = &roots_;
    RobotProgramNode* current = nullptr;
    for (int index : path)
    {
        if (!container || index < 0 || index >= container->size())
        {
            return nullptr;
        }
        current = &(*container)[index];
        container = current->isGroup() ? &current->children : nullptr;
    }
    return current;
}

const RobotProgramNode* RobotRobotProgram::nodeAt(const QVector<int>& path) const
{
    return const_cast<RobotRobotProgram*>(this)->nodeAt(path);
}

bool RobotRobotProgram::removeAtPath(const QVector<int>& path)
{
    if (path.isEmpty())
    {
        return false;
    }

    QVector<int> parentPath = path;
    const int childIndex = parentPath.takeLast();
    QVector<RobotProgramNode>* container = containerForParent(parentPath);
    if (!container || childIndex < 0 || childIndex >= container->size())
    {
        return false;
    }

    container->removeAt(childIndex);
    flatDirty_ = true;
    return true;
}

bool RobotRobotProgram::insertNode(const QVector<int>& parentPath, int index, RobotProgramNode node)
{
    QVector<RobotProgramNode>* container = containerForParent(parentPath);
    if (!container)
    {
        return false;
    }

    if (index < 0 || index > container->size())
    {
        index = container->size();
    }

    container->insert(index, std::move(node));
    flatDirty_ = true;
    return true;
}

bool RobotRobotProgram::moveNode(
    const QVector<int>& fromPath,
    const QVector<int>& toParentPath,
    int toIndex)
{
    if (fromPath.isEmpty())
    {
        return false;
    }

    if (isPrefixPath(fromPath, toParentPath) && fromPath.size() < toParentPath.size())
    {
        return false;
    }

    RobotProgramNode* sourceNode = nodeAt(fromPath);
    if (!sourceNode)
    {
        return false;
    }

    const RobotProgramNode movedNode = *sourceNode;
    QVector<int> adjustedParentPath = toParentPath;
    int adjustedIndex = toIndex;
    adjustDropTargetAfterRemoval(fromPath, adjustedParentPath, adjustedIndex);

    if (!removeAtPath(fromPath))
    {
        return false;
    }

    if (!insertNode(adjustedParentPath, adjustedIndex, movedNode))
    {
        return false;
    }

    flatDirty_ = true;
    return true;
}

QVector<int> RobotRobotProgram::pathFromString(const QString& text)
{
    QVector<int> path;
    for (const QString& part : text.split(QLatin1Char('/'), Qt::SkipEmptyParts))
    {
        bool ok = false;
        const int value = part.toInt(&ok);
        if (ok)
        {
            path.append(value);
        }
    }
    return path;
}

QString RobotRobotProgram::pathToString(const QVector<int>& path)
{
    QStringList parts;
    for (int index : path)
    {
        parts.append(QString::number(index));
    }
    return parts.join(QLatin1Char('/'));
}

void RobotRobotProgram::invalidateFlatCache() const
{
    flatDirty_ = true;
}

void RobotRobotProgram::rebuildFlatCache() const
{
    if (!flatDirty_)
    {
        return;
    }

    flatCache_.clear();
    flatPaths_.clear();
    flattenRecursive(roots_, {}, flatCache_, flatPaths_);
    flatDirty_ = false;
}

int RobotRobotProgram::instructionCount() const
{
    rebuildFlatCache();
    return flatCache_.size();
}

const QVector<RobotMotionInstruction>& RobotRobotProgram::instructions() const
{
    rebuildFlatCache();
    return flatCache_;
}

bool RobotRobotProgram::removeInstruction(int flatIndex)
{
    rebuildFlatCache();
    if (flatIndex < 0 || flatIndex >= flatPaths_.size())
    {
        return false;
    }
    return removeAtPath(flatPaths_[flatIndex]);
}

QVector<int> RobotRobotProgram::flatIndexToPath(int flatIndex) const
{
    rebuildFlatCache();
    if (flatIndex < 0 || flatIndex >= flatPaths_.size())
    {
        return {};
    }
    return flatPaths_[flatIndex];
}

int RobotRobotProgram::pathToFlatIndex(const QVector<int>& path) const
{
    rebuildFlatCache();
    for (int index = 0; index < flatPaths_.size(); ++index)
    {
        if (flatPaths_[index] == path)
        {
            return index;
        }
    }
    return -1;
}

void RobotRobotProgram::importFlatInstructions(const QVector<RobotMotionInstruction>& flat)
{
    roots_.clear();
    for (const RobotMotionInstruction& instruction : flat)
    {
        roots_.append(RobotProgramNode::makeInstruction(instruction));
    }
    flatDirty_ = true;
}

bool RobotRobotProgram::mutateInstructionAtFlatIndex(
    int flatIndex,
    const std::function<void(RobotMotionInstruction&)>& mutator)
{
    rebuildFlatCache();
    if (flatIndex < 0 || flatIndex >= flatPaths_.size() || !mutator)
    {
        return false;
    }

    RobotProgramNode* node = nodeAt(flatPaths_[flatIndex]);
    if (!node || !node->isInstruction())
    {
        return false;
    }

    mutator(node->instruction);
    flatDirty_ = true;
    return true;
}

void RobotRobotProgram::forEachInstructionNode(
    const std::function<void(RobotMotionInstruction&, const QVector<int>&)>& visitor)
{
    if (!visitor)
    {
        return;
    }

    std::function<void(QVector<RobotProgramNode>&, const QVector<int>&)> walk;
    walk = [&](QVector<RobotProgramNode>& nodes, const QVector<int>& parentPrefix) {
        for (int index = 0; index < nodes.size(); ++index)
        {
            RobotProgramNode& node = nodes[index];
            QVector<int> path = parentPrefix;
            path.append(index);
            if (node.isGroup())
            {
                walk(node.children, path);
                continue;
            }
            visitor(node.instruction, path);
        }
    };
    walk(roots_, {});
}

void RobotRobotProgram::forEachInstructionNode(
    const std::function<void(const RobotMotionInstruction&, const QVector<int>&)>& visitor) const
{
    if (!visitor)
    {
        return;
    }

    std::function<void(const QVector<RobotProgramNode>&, const QVector<int>&)> walk;
    walk = [&](const QVector<RobotProgramNode>& nodes, const QVector<int>& parentPrefix) {
        for (int index = 0; index < nodes.size(); ++index)
        {
            const RobotProgramNode& node = nodes[index];
            QVector<int> path = parentPrefix;
            path.append(index);
            if (node.isGroup())
            {
                walk(node.children, path);
                continue;
            }
            visitor(node.instruction, path);
        }
    };
    walk(roots_, {});
}

void RobotRobotProgram::forEachNode(
    const std::function<void(RobotProgramNode&, const QVector<int>&)>& visitor)
{
    if (!visitor)
    {
        return;
    }

    std::function<void(QVector<RobotProgramNode>&, const QVector<int>&)> walk;
    walk = [&](QVector<RobotProgramNode>& nodes, const QVector<int>& parentPrefix) {
        for (int index = 0; index < nodes.size(); ++index)
        {
            RobotProgramNode& node = nodes[index];
            QVector<int> path = parentPrefix;
            path.append(index);
            visitor(node, path);
            if (node.isGroup())
            {
                walk(node.children, path);
            }
        }
    };
    walk(roots_, {});
}
