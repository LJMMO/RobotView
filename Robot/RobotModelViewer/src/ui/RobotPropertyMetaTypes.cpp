#include "ui/RobotPropertyMetaTypes.h"

#include "comm/RobotCommTypes.h"
#include "core/RobotTypes.h"
#include "device/RobotArmDevice.h"
#include "model/RobotWorldFloorGrid.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "msg/RobotPropertyPayload.h"
#include "msg/RobotPropertySelection.h"
#include "ui/osg/RobotOsgModelInfo.h"
#include "ui/osg/RobotViewportState.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"

void robotRegisterPropertyMetaTypes()
{
    // RobotPropertyPayload / RobotPropertySelection 由 RobotMessageBus 构造时注册。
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
    qRegisterMetaType<RobotArmDeviceRef>("RobotArmDeviceRef");
    qRegisterMetaType<RobotArmDeviceState>("RobotArmDeviceState");
    qRegisterMetaType<RobotArmJointState>("RobotArmJointState");
    qRegisterMetaType<RobotPoseWaypointData>("RobotPoseWaypointData");
    qRegisterMetaType<RobotPoseWaypointBatch>("RobotPoseWaypointBatch");
    qRegisterMetaType<RobotViewportState>("RobotViewportState");
    qRegisterMetaType<std::shared_ptr<RobotArmDevice>>("std::shared_ptr<RobotArmDevice>");
}
