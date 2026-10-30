#ifndef _ROBOTAPPLICATIONSERVICES_WAYPOINT_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_WAYPOINT_SERVICE_H_
#include "RobotExport.h"

#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "station/RobotServiceContext.h"
#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

class ROBOTAPPLICATIONSERVICES_API RobotWaypointService
{
public:
    bool handleAdded(const RobotPoseWaypointData& data, RobotServiceContext& context)
    {
        if (!context.bus() || data.id.isEmpty())
        {
            return false;
        }

        context.publishTopic(
            RobotMessageTopics::ScenePoseWaypointUpdated(),
            QStringLiteral("applicationServices"),
            RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, data));
        return true;
    }

    bool handleBatchAdded(const RobotPoseWaypointBatch& batch, RobotServiceContext& context)
    {
        if (!context.bus() || batch.all().empty())
        {
            return false;
        }

        context.publishTopic(
            RobotMessageTopics::ScenePoseWaypointBatchUpdated(),
            QStringLiteral("applicationServices"),
            RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, batch));
        return true;
    }

    bool handleBatchRemoved(const RobotPoseWaypointBatch& batch, RobotServiceContext& context)
    {
        if (!context.bus() || batch.all().empty())
        {
            return false;
        }

        RobotPoseWaypointBatch removal = batch;
        removal.remove = true;
        context.publishTopic(
            RobotMessageTopics::ScenePoseWaypointBatchUpdated(),
            QStringLiteral("applicationServices"),
            RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, removal));
        return true;
    }

    bool handleRemoved(const QString& id, RobotServiceContext& context)
    {
        if (!context.bus() || id.isEmpty())
        {
            return false;
        }

        context.publishTopic(
            RobotMessageTopics::ScenePoseWaypointUpdated(),
            QStringLiteral("applicationServices"),
            RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, id));
        return true;
    }

    bool handleTransformed(const RobotPoseWaypointData& data, RobotServiceContext& context)
    {
        if (!context.bus() || data.id.isEmpty())
        {
            return false;
        }

        context.publishTopic(
            RobotMessageTopics::ScenePoseWaypointUpdated(),
            QStringLiteral("applicationServices"),
            RobotPropertyPayload::make(RobotPropertyPageIds::PoseWaypoint, data));
        return true;
    }

    bool commitPoseWaypointProps(const RobotPoseWaypointData& data, RobotServiceContext& context)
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
};

#endif
