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

        const std::vector<Pose6d>& approachMm,

        const std::vector<Pose6d>& machiningMm,

        const std::vector<Pose6d>& retractMm,

        RobotServiceContext& context)

    {

        Q_UNUSED(context);

        if (!appendHandler_)

        {

            return false;

        }

        return appendHandler_(approachMm, machiningMm, retractMm, nullptr);

    }



    bool previewPath(

        const std::vector<Pose6d>& posesMm,

        bool showAxisX,

        bool showAxisY,

        bool showAxisZ,

        bool showPathLines,

        RobotServiceContext& context) const

    {

        if (!context.bus())

        {

            return false;

        }



        RobotCommandTpPreviewPathResult result;

        result.posesMm = posesMm;

        result.showAxisX = showAxisX;

        result.showAxisY = showAxisY;

        result.showAxisZ = showAxisZ;

        result.showPathLines = showPathLines;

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

