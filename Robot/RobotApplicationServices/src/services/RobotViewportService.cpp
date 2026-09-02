#include "services/RobotViewportService.h"

#include "station/RobotServiceContext.h"

#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"

bool RobotViewportService::commitViewportChanged(
    const RobotPropertyPayload& payload,
    RobotServiceContext& context)
{
    if (!context.bus())
    {
        return false;
    }

    context.publishTopic(
        RobotMessageTopics::SceneViewportUpdated(),
        QStringLiteral("applicationServices"),
        payload);
    return true;
}
