#include "station/RobotMessageHandlerRegistry.h"

#include "msg/RobotMessageBus.h"

void RobotMessageHandlerRegistry::bind(
    const QString& topicPattern,
    const QString& handlerId,
    Handler handler)
{
    if (topicPattern.isEmpty() || handlerId.isEmpty() || !handler)
    {
        return;
    }

    if (handlerIndexById_.contains(handlerId))
    {
        bindings_[handlerIndexById_.value(handlerId)] = {topicPattern, handlerId, std::move(handler)};
        return;
    }

    handlerIndexById_.insert(handlerId, bindings_.size());
    bindings_.push_back({topicPattern, handlerId, std::move(handler)});
}

void RobotMessageHandlerRegistry::unbind(const QString& handlerId)
{
    const auto it = handlerIndexById_.find(handlerId);
    if (it == handlerIndexById_.end())
    {
        return;
    }

    const int index = it.value();
    bindings_.removeAt(index);
    handlerIndexById_.remove(handlerId);
    handlerIndexById_.clear();
    for (int i = 0; i < bindings_.size(); ++i)
    {
        handlerIndexById_.insert(bindings_.at(i).handlerId, i);
    }
}

void RobotMessageHandlerRegistry::dispatch(
    const RobotMessageEnvelope& envelope,
    RobotServiceContext& context) const
{
    for (const Binding& binding : bindings_)
    {
        if (RobotMessageBus::topicMatches(binding.pattern, envelope.topic))
        {
            binding.handler(envelope, context);
        }
    }
}

QStringList RobotMessageHandlerRegistry::handlerIdsForTopic(const QString& topic) const
{
    QStringList ids;
    for (const Binding& binding : bindings_)
    {
        if (RobotMessageBus::topicMatches(binding.pattern, topic))
        {
            ids.append(binding.handlerId);
        }
    }
    return ids;
}

QStringList RobotMessageHandlerRegistry::registeredHandlerIds() const
{
    QStringList ids;
    ids.reserve(bindings_.size());
    for (const Binding& binding : bindings_)
    {
        ids.append(binding.handlerId);
    }
    return ids;
}

QVector<QString> RobotMessageHandlerRegistry::dispatchPatterns() const
{
    QVector<QString> patterns;
    patterns.reserve(bindings_.size());
    for (const Binding& binding : bindings_)
    {
        if (!patterns.contains(binding.pattern))
        {
            patterns.append(binding.pattern);
        }
    }
    return patterns;
}
