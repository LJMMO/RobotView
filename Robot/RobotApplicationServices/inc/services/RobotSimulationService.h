#ifndef _ROBOTAPPLICATIONSERVICES_SIMULATION_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_SIMULATION_SERVICE_H_
#include "RobotExport.h"

#include <functional>

class RobotServiceContext;

class ROBOTAPPLICATIONSERVICES_API RobotSimulationService
{
public:
    using VoidHandler = std::function<void()>;
    using SpeedHandler = std::function<void(double speed)>;

    void setPlayHandler(VoidHandler handler) { playHandler_ = std::move(handler); }
    void setPauseHandler(VoidHandler handler) { pauseHandler_ = std::move(handler); }
    void setStopHandler(VoidHandler handler) { stopHandler_ = std::move(handler); }
    void setSpeedHandler(SpeedHandler handler) { speedHandler_ = std::move(handler); }

    void handlePlay(RobotServiceContext& context) const;
    void handlePause(RobotServiceContext& context) const;
    void handleStop(RobotServiceContext& context) const;
    void handleSpeed(double speed, RobotServiceContext& context) const;

private:
    VoidHandler playHandler_;
    VoidHandler pauseHandler_;
    VoidHandler stopHandler_;
    SpeedHandler speedHandler_;
};

#endif
