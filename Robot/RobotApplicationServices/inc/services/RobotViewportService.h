#ifndef _ROBOTAPPLICATIONSERVICES_VIEWPORT_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_VIEWPORT_SERVICE_H_
#include "RobotExport.h"

class RobotPropertyPayload;
class RobotServiceContext;

class ROBOTAPPLICATIONSERVICES_API RobotViewportService
{
public:
    bool commitViewportChanged(const RobotPropertyPayload& payload, RobotServiceContext& context);
};

#endif
