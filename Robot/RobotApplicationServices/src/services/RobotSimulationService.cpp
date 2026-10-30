#include "services/RobotSimulationService.h"

#include "station/RobotServiceContext.h"

void RobotSimulationService::handlePlay(RobotServiceContext& context) const
{
    Q_UNUSED(context);
    if (playHandler_)
    {
        playHandler_();
    }
}

void RobotSimulationService::handlePause(RobotServiceContext& context) const
{
    Q_UNUSED(context);
    if (pauseHandler_)
    {
        pauseHandler_();
    }
}

void RobotSimulationService::handleStop(RobotServiceContext& context) const
{
    Q_UNUSED(context);
    if (stopHandler_)
    {
        stopHandler_();
    }
}

void RobotSimulationService::handleSpeed(double speed, RobotServiceContext& context) const
{
    Q_UNUSED(context);
    if (speedHandler_)
    {
        speedHandler_(speed);
    }
}
