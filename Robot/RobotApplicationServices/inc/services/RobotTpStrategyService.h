#ifndef _ROBOTAPPLICATIONSERVICES_TP_STRATEGY_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_TP_STRATEGY_SERVICE_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "events/RobotCommandEvents.h"
#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "station/RobotServiceContext.h"

#include <functional>
#include <vector>

class ROBOTAPPLICATIONSERVICES_API RobotTpStrategyService
{
public:
    using AppendHandler = std::function<bool(
        const std::vector<Pose6d>&,
        const std::vector<Pose6d>&,
        const std::vector<Pose6d>&,
        QString*)>;

    void setAppendPolishingHandler(AppendHandler handler) { appendHandler_ = std::move(handler); }

    bool appendPolishingTrajectory(
        const std::vector<Pose6d>& approachMeters,
        const std::vector<Pose6d>& machiningMeters,
        const std::vector<Pose6d>& retractMeters,
        RobotServiceContext& context)
    {
        Q_UNUSED(context);
        if (!appendHandler_)
        {
            return false;
        }
        return appendHandler_(approachMeters, machiningMeters, retractMeters, nullptr);
    }

    bool previewPath(
        const std::vector<Pose6d>& posesMeters,
        RobotServiceContext& context) const
    {
        if (!context.bus())
        {
            return false;
        }

        RobotCommandTpPreviewPathResult result;
        result.posesMeters = posesMeters;
        context.publishTopic(
            RobotMessageTopics::CommandTpPreviewPathResult(),
            QStringLiteral("applicationServices"),
            RobotPropertyPayload::make(QStringLiteral("tpPreviewPathResult"), result));
        return true;
    }

private:
    AppendHandler appendHandler_;
};

#endif
