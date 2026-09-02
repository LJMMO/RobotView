#ifndef _ROBOTAPPLICATIONSERVICES_PROGRAM_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_PROGRAM_SERVICE_H_
#include "RobotExport.h"

#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

class RobotApplicationState;
class RobotServiceContext;

class ROBOTAPPLICATIONSERVICES_API RobotProgramService
{
public:
    void setApplicationState(RobotApplicationState* state) { applicationState_ = state; }

    bool commitLogicInstruction(const RobotLogicInstructionData& data, RobotServiceContext& context);
    bool commitCallInstruction(const RobotCallInstructionData& data, RobotServiceContext& context);
    bool commitFrameInstruction(const RobotFrameInstructionData& data, RobotServiceContext& context);

private:
    RobotApplicationState* applicationState_ = nullptr;
};

#endif
