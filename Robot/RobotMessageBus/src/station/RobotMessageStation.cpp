#include "station/RobotMessageStation.h"

#include "msg/RobotMessageTopics.h"
#include "msg/RobotUndoKeyHelper.h"
#include "msg/RobotUndoTypes.h"
#include "station/RobotMessageTrafficPolicy.h"

#include <QDebug>
#include <QSet>
#include <stdexcept>

namespace
{
QVector<QString> mergedDispatchPatterns(const QVector<QString>& registryPatterns)
{
    QSet<QString> patterns;
    for (const QString& pattern : registryPatterns)
    {
        patterns.insert(pattern);
    }

    patterns.insert(RobotMessageTopics::propertyCommitAny());
    patterns.insert(RobotMessageTopics::CommandRequestAny());
    patterns.insert(RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmUpdated()));
    patterns.insert(RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmReady()));
    patterns.insert(RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmRemoved()));
    patterns.insert(RobotMessageTopics::armTopicAny(RobotMessageTopics::ArmJointsEdited()));
    patterns.insert(RobotMessageTopics::PoseWaypointAdded());
    patterns.insert(RobotMessageTopics::PoseWaypointRemoved());
    patterns.insert(RobotMessageTopics::PoseWaypointBatchAdded());
    patterns.insert(RobotMessageTopics::PoseWaypointBatchRemoved());
    patterns.insert(RobotMessageTopics::PoseWaypointTransformed());
    patterns.insert(RobotMessageTopics::ViewportChanged());
    patterns.insert(RobotMessageTopics::ProgramInstructionUpdated());

    return patterns.values().toVector();
}
}

RobotMessageStation::RobotMessageStation(QObject* parent)
    : QObject(parent)
{
}

void RobotMessageStation::setBus(RobotMessageBus* bus)
{
    if (bus_ == bus)
    {
        return;
    }

    detachDispatch();
    bus_ = bus;
    serviceContext_.setBus(bus_);
}

void RobotMessageStation::setUndoManager(RobotUndoManager* manager)
{
    undoManager_ = manager;
    serviceContext_.setUndoManager(manager);
}

void RobotMessageStation::setPropertyCommitBaselineProvider(PropertyCommitBaselineProvider provider)
{
    propertyCommitBaselineProvider_ = std::move(provider);
}

void RobotMessageStation::setActiveArmIdProvider(ActiveArmIdProvider provider)
{
    activeArmIdProvider_ = std::move(provider);
}

void RobotMessageStation::attachDispatch()
{
    if (!bus_ || !dispatchSubscriptions_.isEmpty())
    {
        return;
    }

    const QVector<QString> patterns = mergedDispatchPatterns(registry_.dispatchPatterns());
    for (const QString& pattern : patterns)
    {
        dispatchSubscriptions_.push_back(bus_->subscribe(
            pattern,
            [this](const RobotMessageEnvelope& envelope) { dispatchEnvelope(envelope); }));
    }
}

void RobotMessageStation::detachDispatch()
{
    if (!bus_)
    {
        dispatchSubscriptions_.clear();
        return;
    }

    for (RobotMessageBus::SubscriptionId id : dispatchSubscriptions_)
    {
        bus_->unsubscribe(id);
    }
    dispatchSubscriptions_.clear();
}

void RobotMessageStation::publish(
    const QString& topic,
    const QString& sourceModuleId,
    const RobotPropertyPayload& payload) const
{
    if (!bus_)
    {
        return;
    }

    RobotMessageTrafficPolicy::warnIfDisallowed(topic, sourceModuleId);
    bus_->publish(topic, sourceModuleId, payload);
}

void RobotMessageStation::dispatchEnvelope(const RobotMessageEnvelope& envelope)
{
    const QStringList handlerIds = registry_.handlerIdsForTopic(envelope.topic);
    if (handlerIds.isEmpty())
    {
        return;
    }

    if (undoManager_
        && propertyCommitBaselineProvider_
        && envelope.topic.startsWith(QStringLiteral("property/commit/"))
        && !robotIsUndoRedoSource(envelope.sourceModuleId)
        && !robotIsStationCommitSource(envelope.sourceModuleId))
    {
        const RobotPropertyPayload baseline =
            propertyCommitBaselineProvider_(envelope.payload.pageId());
        if (!baseline.isNull())
        {
            const QString contextArmId = activeArmIdProvider_ ? activeArmIdProvider_() : QString();
            undoManager_->recordAndPublish(
                bus_,
                RobotUndoCommandIds::PropertyCommitPrefix + envelope.payload.pageId(),
                envelope.topic,
                robotStationCommitSourceId(),
                baseline,
                envelope.payload,
                RobotUndoKeyHelper::mergeKeyForPropertyCommit(envelope.payload, contextArmId),
                RobotUndoKeyHelper::descriptionForPropertyCommit(envelope.payload),
                RobotUndoKeyHelper::targetKeyForPropertyCommit(envelope.payload, contextArmId));
            return;
        }
    }

    try
    {
        registry_.dispatch(envelope, serviceContext_);
    }
    catch (const std::exception& ex)
    {
        qWarning(
            "Message station dispatch failed topic=%s handlers=%s error=%s",
            qPrintable(envelope.topic),
            qPrintable(handlerIds.join(QLatin1Char(','))),
            ex.what());
    }
    catch (...)
    {
        qWarning(
            "Message station dispatch failed with unknown error topic=%s handlers=%s",
            qPrintable(envelope.topic),
            qPrintable(handlerIds.join(QLatin1Char(','))));
    }
}
