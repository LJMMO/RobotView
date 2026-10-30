#include "station/RobotServiceContext.h"

#include "msg/RobotMessageBus.h"
#include "msg/RobotPropertyPayload.h"

void RobotServiceContext::publishTopic(
    const QString& topic,
    const QString& sourceModuleId,
    const RobotPropertyPayload& payload) const
{
    if (bus_)
    {
        bus_->publish(topic, sourceModuleId, payload);
    }
}
