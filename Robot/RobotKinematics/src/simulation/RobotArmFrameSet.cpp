#include "simulation/RobotArmFrameSet.h"

#include "simulation/RobotArmFrameKinematics.h"

#include <QtGlobal>
#include <QUuid>

namespace
{
QString newFrameId()
{
    return QUuid::createUuid().toString(QUuid::WithoutBraces);
}
} // namespace

QString robotArmFrameKindLabel(RobotArmFrameKind kind)
{
    switch (kind)
    {
    case RobotArmFrameKind::User:
        return QStringLiteral("用户坐标系");
    case RobotArmFrameKind::Tool:
        return QStringLiteral("工具坐标系");
    }
    return QStringLiteral("未知");
}

QString RobotArmFrameSet::defaultUserFrameId()
{
    return QStringLiteral("frame-user-world");
}

QString RobotArmFrameSet::defaultToolFrameId()
{
    return QStringLiteral("frame-tool-zero");
}

RobotArmFrameSet RobotArmFrameSet::createDefault()
{
    RobotArmFrameSet frameSet;
    frameSet.ensureDefaults();
    return frameSet;
}

void RobotArmFrameSet::ensureDefaults()
{
    if (entries_.isEmpty())
    {
        RobotArmFrameEntry userFrame;
        userFrame.id = defaultUserFrameId();
        userFrame.name = QStringLiteral("World");
        userFrame.kind = RobotArmFrameKind::User;
        userFrame.controllerIndex = 0;
        entries_.push_back(userFrame);

        RobotArmFrameEntry toolFrame;
        toolFrame.id = defaultToolFrameId();
        toolFrame.name = QStringLiteral("Tool0");
        toolFrame.kind = RobotArmFrameKind::Tool;
        toolFrame.controllerIndex = 1;
        entries_.push_back(toolFrame);
    }

    if (activeUserFrameId_.isEmpty() || !findEntry(activeUserFrameId_))
    {
        activeUserFrameId_ = defaultUserFrameId();
    }
    if (activeToolFrameId_.isEmpty() || !findEntry(activeToolFrameId_))
    {
        activeToolFrameId_ = defaultToolFrameId();
    }

    if (RobotArmFrameEntry* toolFrame = findEntry(defaultToolFrameId()))
    {
        toolFrame->poseInFlange = Pose6d{};
        toolFrame->poseInWorld = Pose6d{};
    }
}

void RobotArmFrameSet::setActiveUserFrameId(const QString& frameId)
{
    if (findEntry(frameId))
    {
        activeUserFrameId_ = frameId;
    }
}

void RobotArmFrameSet::setActiveToolFrameId(const QString& frameId)
{
    if (findEntry(frameId))
    {
        activeToolFrameId_ = frameId;
    }
}

QVector<RobotArmFrameEntry> RobotArmFrameSet::entriesByKind(RobotArmFrameKind kind) const
{
    QVector<RobotArmFrameEntry> filtered;
    for (const RobotArmFrameEntry& entry : entries_)
    {
        if (entry.kind == kind)
        {
            filtered.push_back(entry);
        }
    }
    return filtered;
}

const RobotArmFrameEntry* RobotArmFrameSet::findEntry(const QString& frameId) const
{
    for (const RobotArmFrameEntry& entry : entries_)
    {
        if (entry.id == frameId)
        {
            return &entry;
        }
    }
    return nullptr;
}

RobotArmFrameEntry* RobotArmFrameSet::findEntry(const QString& frameId)
{
    for (RobotArmFrameEntry& entry : entries_)
    {
        if (entry.id == frameId)
        {
            return &entry;
        }
    }
    return nullptr;
}

int RobotArmFrameSet::nextControllerIndex(RobotArmFrameKind kind) const
{
    int maxIndex = kind == RobotArmFrameKind::Tool ? 0 : -1;
    for (const RobotArmFrameEntry& entry : entries_)
    {
        if (entry.kind == kind)
        {
            maxIndex = qMax(maxIndex, entry.controllerIndex);
        }
    }
    return maxIndex + 1;
}

bool RobotArmFrameSet::addEntry(const RobotArmFrameEntry& entry, QString* outError)
{
    if (entry.name.trimmed().isEmpty())
    {
        if (outError)
        {
            *outError = QStringLiteral("坐标系名称不能为空。");
        }
        return false;
    }

    RobotArmFrameEntry newEntry = entry;
    if (newEntry.id.isEmpty())
    {
        newEntry.id = newFrameId();
    }
    if (findEntry(newEntry.id))
    {
        if (outError)
        {
            *outError = QStringLiteral("坐标系 id 已存在。");
        }
        return false;
    }

    for (const RobotArmFrameEntry& existing : entries_)
    {
        if (existing.kind == newEntry.kind && existing.controllerIndex == newEntry.controllerIndex)
        {
            if (outError)
            {
                *outError = QStringLiteral("控制器编号 %1 已被占用。").arg(newEntry.controllerIndex);
            }
            return false;
        }
    }

    entries_.push_back(newEntry);
    if (newEntry.kind == RobotArmFrameKind::User)
    {
        activeUserFrameId_ = newEntry.id;
    }
    else
    {
        activeToolFrameId_ = newEntry.id;
    }
    return true;
}

bool RobotArmFrameSet::removeEntry(const QString& frameId, QString* outError)
{
    if (frameId == defaultUserFrameId() || frameId == defaultToolFrameId())
    {
        if (outError)
        {
            *outError = QStringLiteral("默认坐标系不可删除。");
        }
        return false;
    }

    for (int index = 0; index < entries_.size(); ++index)
    {
        if (entries_.at(index).id != frameId)
        {
            continue;
        }

        const RobotArmFrameKind removedKind = entries_.at(index).kind;
        entries_.removeAt(index);
        ensureDefaults();
        if (removedKind == RobotArmFrameKind::User && activeUserFrameId_ == frameId)
        {
            activeUserFrameId_ = defaultUserFrameId();
        }
        if (removedKind == RobotArmFrameKind::Tool && activeToolFrameId_ == frameId)
        {
            activeToolFrameId_ = defaultToolFrameId();
        }
        return true;
    }

    if (outError)
    {
        *outError = QStringLiteral("未找到坐标系：%1").arg(frameId);
    }
    return false;
}
