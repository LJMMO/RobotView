#include "msg/RobotUndoManager.h"

#include "msg/RobotMessageBus.h"

QString robotUndoSourceId()
{
    return QStringLiteral("__undo__");
}

QString robotRedoSourceId()
{
    return QStringLiteral("__redo__");
}

QString robotStationCommitSourceId()
{
    return QStringLiteral("__station_commit__");
}

bool robotIsUndoRedoSource(const QString& sourceModuleId)
{
    return sourceModuleId == robotUndoSourceId() || sourceModuleId == robotRedoSourceId();
}

bool robotIsStationCommitSource(const QString& sourceModuleId)
{
    return sourceModuleId == robotStationCommitSourceId();
}

RobotUndoManager::RobotUndoManager(QObject* parent)
    : QObject(parent)
{
}

QString RobotUndoManager::undoDescription() const
{
    return undoStack_.isEmpty() ? QString() : undoStack_.constLast().description;
}

QString RobotUndoManager::redoDescription() const
{
    return redoStack_.isEmpty() ? QString() : redoStack_.constLast().description;
}

void RobotUndoManager::clear()
{
    if (undoStack_.isEmpty() && redoStack_.isEmpty())
    {
        return;
    }
    undoStack_.clear();
    redoStack_.clear();
    Q_EMIT undoRedoChanged();
}

void RobotUndoManager::applyInverseFields(
    RobotUndoRecord& record,
    const InversePublish* undoInverse,
    const InversePublish* redoInverse)
{
    if (undoInverse && !undoInverse->topic.isEmpty())
    {
        record.undoTopic = undoInverse->topic;
        record.undoPayload = undoInverse->payload;
    }
    if (redoInverse && !redoInverse->topic.isEmpty())
    {
        record.redoTopic = redoInverse->topic;
        record.redoPayload = redoInverse->payload;
    }
}

void RobotUndoManager::pushRecordEntry(const RobotUndoRecord& record)
{
    undoStack_.push_back(record);
    redoStack_.clear();
    trimUndoStack();
    Q_EMIT undoRedoChanged();
}

void RobotUndoManager::trimUndoStack()
{
    while (undoStack_.size() > RobotUndoLimits::MaxUndoSteps)
    {
        undoStack_.removeFirst();
    }
}

void RobotUndoManager::pushRecord(
    const QString& commandId,
    const QString& topic,
    const RobotPropertyPayload& before,
    const RobotPropertyPayload& after,
    const QString& mergeKey,
    const QString& description,
    const QString& targetKey,
    const InversePublish* undoInverse,
    const InversePublish* redoInverse)
{
    if (!mergeKey.isEmpty() && !undoStack_.isEmpty() && undoStack_.constLast().mergeKey == mergeKey)
    {
        undoStack_.last().after = after;
        undoStack_.last().description = description;
        Q_EMIT undoRedoChanged();
        return;
    }

    RobotUndoRecord record;
    record.commandId = commandId;
    record.topic = topic;
    record.targetKey = targetKey;
    record.mergeKey = mergeKey;
    record.description = description;
    record.before = before;
    record.after = after;
    applyInverseFields(record, undoInverse, redoInverse);
    pushRecordEntry(record);
}

void RobotUndoManager::recordAndPublish(
    RobotMessageBus* bus,
    const QString& commandId,
    const QString& topic,
    const QString& sourceModuleId,
    const RobotPropertyPayload& before,
    const RobotPropertyPayload& after,
    const QString& mergeKey,
    const QString& description,
    const QString& targetKey,
    const InversePublish* undoInverse,
    const InversePublish* redoInverse)
{
    if (!bus)
    {
        return;
    }

    if (robotIsUndoRedoSource(sourceModuleId))
    {
        bus->publish(topic, sourceModuleId, after);
        emitMutationApplied(topic, after);
        return;
    }

    if (!mergeKey.isEmpty() && !undoStack_.isEmpty() && undoStack_.constLast().mergeKey == mergeKey)
    {
        undoStack_.last().after = after;
        undoStack_.last().description = description;
        Q_EMIT undoRedoChanged();
    }
    else
    {
        RobotUndoRecord record;
        record.commandId = commandId;
        record.topic = topic;
        record.targetKey = targetKey;
        record.mergeKey = mergeKey;
        record.description = description;
        record.before = before;
        record.after = after;
        applyInverseFields(record, undoInverse, redoInverse);
        pushRecordEntry(record);
    }

    bus->publish(topic, sourceModuleId, after);
}

void RobotUndoManager::pushAndPublish(
    RobotMessageBus* bus,
    const QString& commandId,
    const QString& topic,
    const QString& sourceModuleId,
    const RobotPropertyPayload& before,
    const RobotPropertyPayload& after,
    const QString& mergeKey,
    const QString& description,
    const QString& targetKey,
    const InversePublish* undoInverse,
    const InversePublish* redoInverse)
{
    if (!bus)
    {
        return;
    }

    if (robotIsUndoRedoSource(sourceModuleId))
    {
        bus->publish(topic, sourceModuleId, after);
        emitMutationApplied(topic, after);
        return;
    }

    RobotUndoRecord record;
    record.commandId = commandId;
    record.topic = topic;
    record.targetKey = targetKey;
    record.mergeKey = mergeKey;
    record.description = description;
    record.before = before;
    record.after = after;
    applyInverseFields(record, undoInverse, redoInverse);
    pushRecordEntry(record);

    bus->publish(topic, sourceModuleId, after);
}

void RobotUndoManager::emitMutationApplied(const QString& topic, const RobotPropertyPayload& payload)
{
    Q_EMIT mutationApplied(topic, payload);
}

void RobotUndoManager::publishInverse(RobotMessageBus* bus, const RobotUndoRecord& record, bool redo)
{
    if (!bus)
    {
        return;
    }

    const QString sourceId = redo ? robotRedoSourceId() : robotUndoSourceId();
    QString topic = record.topic;
    RobotPropertyPayload payload = redo ? record.after : record.before;

    if (redo && !record.redoTopic.isEmpty())
    {
        topic = record.redoTopic;
        payload = record.redoPayload;
    }
    else if (!redo && !record.undoTopic.isEmpty())
    {
        topic = record.undoTopic;
        payload = record.undoPayload;
    }

    bus->publish(topic, sourceId, payload);
    emitMutationApplied(topic, payload);
}

void RobotUndoManager::undo(RobotMessageBus* bus)
{
    if (!bus || undoStack_.isEmpty())
    {
        return;
    }

    const RobotUndoRecord record = undoStack_.takeLast();
    redoStack_.push_back(record);
    publishInverse(bus, record, false);
    Q_EMIT undoRedoChanged();
}

void RobotUndoManager::redo(RobotMessageBus* bus)
{
    if (!bus || redoStack_.isEmpty())
    {
        return;
    }

    const RobotUndoRecord record = redoStack_.takeLast();
    undoStack_.push_back(record);
    trimUndoStack();
    publishInverse(bus, record, true);
    Q_EMIT undoRedoChanged();
}
