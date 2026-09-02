#ifndef _ROBOTAPPLICATIONSERVICES_REGISTER_HANDLERS_H_
#define _ROBOTAPPLICATIONSERVICES_REGISTER_HANDLERS_H_
#include "RobotExport.h"

class RobotMessageHandlerRegistry;
class RobotServiceContext;

ROBOTAPPLICATIONSERVICES_API void robotRegisterApplicationHandlers(
    RobotMessageHandlerRegistry& registry,
    RobotServiceContext& context);

#endif
