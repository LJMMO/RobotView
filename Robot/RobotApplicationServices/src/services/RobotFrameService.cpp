#include "services/RobotFrameService.h"

#include "RobotApplicationState.h"
#include "events/RobotFrameEvents.h"
#include "services/RobotArmService.h"
#include "station/RobotServiceContext.h"

#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "simulation/RobotArmFrameKinematics.h"

bool RobotFrameService::commitArmFrame(
    const RobotArmFrameEntry& entry,
    RobotServiceContext& context)
{
    QString armId;
    if (RobotArmService* armService = context.armService())
    {
        armId = armService->activeArmId();
    }
    if (!applicationState_ || armId.isEmpty() || entry.id.isEmpty() || !context.bus())
    {
        return false;
    }

    RobotArmFrameSet& frameSet = applicationState_->frameSetRef(armId);
    RobotArmFrameEntry* existing = frameSet.findEntry(entry.id);
    if (!existing)
    {
        return false;
    }

    *existing = entry;
    existing->id = entry.id;
    existing->kind = entry.kind;
    if (RobotArmFrameKinematics::isDefaultToolFrame(*existing))
    {
        existing->poseInFlange = Pose6d{};
        existing->poseInWorld = Pose6d{};
    }

    RobotArmFrameUpdatedEvent event;
    event.armId = armId;
    event.entry = entry;

    context.publishTopic(
        RobotMessageTopics::ProgramFrameUpdated(),
        QStringLiteral("applicationServices"),
        RobotPropertyPayload::make(QStringLiteral("armFrameUpdated"), event));
    return true;
}
