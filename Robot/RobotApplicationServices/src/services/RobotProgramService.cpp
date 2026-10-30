#include "services/RobotProgramService.h"

#include "RobotApplicationState.h"
#include "events/RobotProgramEvents.h"
#include "services/RobotArmService.h"
#include "services/RobotProgramMutation.h"
#include "station/RobotServiceContext.h"

#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "simulation/RobotRobotProgram.h"

namespace
{
bool publishInstructionUpdated(
    RobotServiceContext& context,
    const QString& armId,
    int index,
    const RobotMotionInstruction& instruction)
{
    if (!context.bus())
    {
        return false;
    }

    RobotProgramInstructionUpdatedEvent event;
    event.armId = armId;
    event.index = index;
    event.instruction = instruction;

    context.publishTopic(
        RobotMessageTopics::ProgramInstructionUpdated(),
        QStringLiteral("applicationServices"),
        RobotPropertyPayload::make(QStringLiteral("programInstructionUpdated"), event));
    return true;
}

QString resolveArmId(RobotServiceContext& context)
{
    if (RobotArmService* armService = context.armService())
    {
        return armService->activeArmId();
    }
    return QString();
}
}

bool RobotProgramService::commitLogicInstruction(
    const RobotLogicInstructionData& data,
    RobotServiceContext& context)
{
    const QString armId = resolveArmId(context);
    if (!applicationState_ || armId.isEmpty() || data.index < 0)
    {
        return false;
    }

    RobotRobotProgram& program = applicationState_->programSetRef(armId).activeProgram();
    const bool changed = RobotProgramMutation::applyLogicInstructionEdit(program, data.index, data.instruction);
    if (!changed)
    {
        return false;
    }

    return publishInstructionUpdated(context, armId, data.index, data.instruction);
}

bool RobotProgramService::commitCallInstruction(
    const RobotCallInstructionData& data,
    RobotServiceContext& context)
{
    const QString armId = resolveArmId(context);
    if (!applicationState_ || armId.isEmpty() || data.index < 0)
    {
        return false;
    }

    RobotRobotProgram& program = applicationState_->programSetRef(armId).activeProgram();
    const bool changed = RobotProgramMutation::applyCallInstructionEdit(program, data.index, data.instruction);
    if (!changed)
    {
        return false;
    }

    return publishInstructionUpdated(context, armId, data.index, data.instruction);
}

bool RobotProgramService::commitFrameInstruction(
    const RobotFrameInstructionData& data,
    RobotServiceContext& context)
{
    const QString armId = resolveArmId(context);
    if (!applicationState_ || armId.isEmpty() || data.index < 0)
    {
        return false;
    }

    RobotRobotProgram& program = applicationState_->programSetRef(armId).activeProgram();
    const bool changed = RobotProgramMutation::applyFrameInstructionEdit(program, data.index, data.instruction);
    if (!changed)
    {
        return false;
    }

    return publishInstructionUpdated(context, armId, data.index, data.instruction);
}
