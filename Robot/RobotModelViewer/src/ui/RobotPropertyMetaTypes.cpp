#include "ui/RobotPropertyMetaTypes.h"

#include "comm/RobotCommTypes.h"
#include "core/RobotTypes.h"
#include "device/RobotArmDevice.h"
#include "model/RobotWorldFloorGrid.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "ui/RobotPropertyPayload.h"
#include "ui/RobotPropertySelection.h"
#include "ui/osg/RobotOsgModelInfo.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"

void robotRegisterPropertyMetaTypes()
{
    qRegisterMetaType<RobotPropertyPayload>("RobotPropertyPayload");
    qRegisterMetaType<RobotPropertySelection>("RobotPropertySelection");
    qRegisterMetaType<RobotWorldFloorGridParams>("RobotWorldFloorGridParams");
    qRegisterMetaType<RobotOsgModelInfo>("RobotOsgModelInfo");
    qRegisterMetaType<RobotOsgModelPreviewData>("RobotOsgModelPreviewData");
    qRegisterMetaType<RobotMotionInstruction>("RobotMotionInstruction");
    qRegisterMetaType<RobotArmFrameEntry>("RobotArmFrameEntry");
    qRegisterMetaType<RobotArmFrameSet>("RobotArmFrameSet");
    qRegisterMetaType<RobotCommSession>("RobotCommSession");
    qRegisterMetaType<RobotPhysicalEndpoint>("RobotPhysicalEndpoint");
    qRegisterMetaType<RobotVirtualSignal>("RobotVirtualSignal");
    qRegisterMetaType<RobotSignalBinding>("RobotSignalBinding");
    qRegisterMetaType<RobotLogicInstructionData>("RobotLogicInstructionData");
    qRegisterMetaType<RobotFrameInstructionData>("RobotFrameInstructionData");
    qRegisterMetaType<RobotCallInstructionData>("RobotCallInstructionData");
    qRegisterMetaType<RobotPhysicalEndpointData>("RobotPhysicalEndpointData");
    qRegisterMetaType<RobotSignalBindingData>("RobotSignalBindingData");
    qRegisterMetaType<RobotVirtualSignalData>("RobotVirtualSignalData");
    qRegisterMetaType<RobotArmBasicEndEffectorUpdate>("RobotArmBasicEndEffectorUpdate");
    qRegisterMetaType<std::shared_ptr<RobotArmDevice>>("std::shared_ptr<RobotArmDevice>");
}
