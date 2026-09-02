#include "services/RobotArmService.h"

#include "RobotApplicationState.h"
#include "device/RobotArmDevice.h"
#include "station/RobotServiceContext.h"
#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "ui/RobotPropertyPageIds.h"

std::shared_ptr<RobotArmDevice> RobotArmService::activeArm() const
{
    return armDevice(activeArmId());
}

std::shared_ptr<RobotArmDevice> RobotArmService::armDevice(const QString& armId) const
{
    if (!applicationState_ || armId.isEmpty())
    {
        return nullptr;
    }
    return applicationState_->deviceRegistry().armDevice(armId);
}

bool RobotArmService::commitJointState(
    const RobotArmJointState& state,
    RobotServiceContext& context)
{
    if (!applicationState_ || state.arm.armId.isEmpty() || !context.bus())
    {
        return false;
    }

    const std::shared_ptr<RobotArmDevice> arm = armDevice(state.arm.armId);
    if (!arm)
    {
        return false;
    }

    arm->setJointValues(state.jointValues);
    applicationState_->deviceRegistry().bumpRevision(state.arm.armId);

    RobotArmDeviceState deviceState;
    deviceState.arm = state.arm;
    deviceState.frameSet = applicationState_->frameSet(state.arm.armId);

    context.publishTopic(
        RobotMessageTopics::armTopic(state.arm.armId, RobotMessageTopics::ArmUpdated()),
        QStringLiteral("applicationServices"),
        RobotPropertyPayload::make(RobotPropertyPageIds::ArmBasic, deviceState));
    return true;
}
