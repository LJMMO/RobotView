#include "services/RobotCommService.h"

#include "RobotApplicationState.h"
#include "station/RobotServiceContext.h"

#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "ui/RobotPropertyPageIds.h"

namespace
{
template<typename T, typename IdFn>
bool upsertById(QVector<T>& items, const T& value, IdFn idFn)
{
    for (T& existing : items)
    {
        if (idFn(existing) == idFn(value))
        {
            existing = value;
            return true;
        }
    }
    items.push_back(value);
    return true;
}
}

bool RobotCommService::commitCommSession(
    const RobotCommSession& session,
    RobotServiceContext& context)
{
    if (!applicationState_ || !context.bus())
    {
        return false;
    }

    upsertById(
        applicationState_->signalGraph().sessions,
        session,
        [](const RobotCommSession& item) { return item.id; });
    context.publishTopic(
        RobotMessageTopics::CommSessionUpdated(),
        QStringLiteral("applicationServices"),
        RobotPropertyPayload::make(RobotPropertyPageIds::CommSession, session));
    return true;
}

bool RobotCommService::commitPhysicalEndpoint(
    const RobotPhysicalEndpoint& endpoint,
    RobotServiceContext& context)
{
    if (!applicationState_ || !context.bus())
    {
        return false;
    }

    upsertById(
        applicationState_->signalGraph().endpoints,
        endpoint,
        [](const RobotPhysicalEndpoint& item) { return item.id; });
    context.publishTopic(
        RobotMessageTopics::CommEndpointUpdated(),
        QStringLiteral("applicationServices"),
        RobotPropertyPayload::make(RobotPropertyPageIds::PhysicalEndpoint, endpoint));
    return true;
}

bool RobotCommService::commitSignalBinding(
    const RobotSignalBinding& binding,
    RobotServiceContext& context)
{
    if (!applicationState_ || !context.bus())
    {
        return false;
    }

    upsertById(
        applicationState_->signalGraph().bindings,
        binding,
        [](const RobotSignalBinding& item) { return item.id; });
    context.publishTopic(
        RobotMessageTopics::CommBindingUpdated(),
        QStringLiteral("applicationServices"),
        RobotPropertyPayload::make(RobotPropertyPageIds::SignalBinding, binding));
    return true;
}

bool RobotCommService::commitVirtualSignal(
    const RobotVirtualSignalData& data,
    RobotServiceContext& context)
{
    if (!applicationState_ || !context.bus())
    {
        return false;
    }

    upsertById(
        applicationState_->signalGraph().virtualSignals,
        data.signal,
        [](const RobotVirtualSignal& item) { return item.id; });
    context.publishTopic(
        RobotMessageTopics::CommVirtualSignalUpdated(),
        QStringLiteral("applicationServices"),
        RobotPropertyPayload::make(RobotPropertyPageIds::VirtualSignal, data));
    return true;
}
