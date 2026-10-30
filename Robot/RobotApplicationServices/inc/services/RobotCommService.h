#ifndef _ROBOTAPPLICATIONSERVICES_COMM_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_COMM_SERVICE_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"
#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

class RobotApplicationState;
class RobotServiceContext;

class ROBOTAPPLICATIONSERVICES_API RobotCommService
{
public:
    void setApplicationState(RobotApplicationState* state) { applicationState_ = state; }

    bool commitCommSession(const RobotCommSession& session, RobotServiceContext& context);
    bool commitPhysicalEndpoint(const RobotPhysicalEndpoint& endpoint, RobotServiceContext& context);
    bool commitSignalBinding(const RobotSignalBinding& binding, RobotServiceContext& context);
    bool commitVirtualSignal(const RobotVirtualSignalData& data, RobotServiceContext& context);

private:
    RobotApplicationState* applicationState_ = nullptr;
};

#endif
