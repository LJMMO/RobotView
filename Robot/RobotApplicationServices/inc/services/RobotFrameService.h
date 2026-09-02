#ifndef _ROBOTAPPLICATIONSERVICES_FRAME_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_FRAME_SERVICE_H_
#include "RobotExport.h"

#include "simulation/RobotArmFrameSet.h"

class RobotApplicationState;
class RobotServiceContext;

class ROBOTAPPLICATIONSERVICES_API RobotFrameService
{
public:
    void setApplicationState(RobotApplicationState* state) { applicationState_ = state; }

    bool commitArmFrame(const RobotArmFrameEntry& entry, RobotServiceContext& context);

private:
    RobotApplicationState* applicationState_ = nullptr;
};

#endif
