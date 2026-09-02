#include "services/RobotSceneService.h"



#include "events/RobotSceneEvents.h"

#include "station/RobotServiceContext.h"



#include "msg/RobotMessageTopics.h"

#include "msg/RobotPropertyPayload.h"

#include "ui/RobotPropertyPageIds.h"

#include "ui/properties/RobotSharedPropertyPayloadTypes.h"



bool RobotSceneService::commitFloorGrid(

    const RobotWorldFloorGridParams& params,

    RobotServiceContext& context)

{

    if (!context.bus())

    {

        return false;

    }



    RobotSceneFloorGridUpdatedEvent event;

    event.params = params;

    context.publishTopic(

        RobotMessageTopics::SceneFloorGridUpdated(),

        QStringLiteral("applicationServices"),

        RobotPropertyPayload::make(RobotPropertyPageIds::FloorGrid, event));

    return true;

}



bool RobotSceneService::commitCadModel(

    const RobotPropertyPayload& payload,

    RobotServiceContext& context)

{

    if (!context.bus() || payload.isNull())

    {

        return false;

    }



    context.publishTopic(

        RobotMessageTopics::SceneCadModelUpdated(),

        QStringLiteral("applicationServices"),

        payload);

    return true;

}



bool RobotSceneService::commitPoseWaypointProps(

    const RobotPoseWaypointData& data,

    RobotServiceContext& context)

{

    if (!context.bus())

    {

        return false;

    }



    context.publishTopic(

        RobotMessageTopics::ScenePoseWaypointPropsUpdated(),

        QStringLiteral("applicationServices"),

        RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, data));

    return true;

}

