#ifndef _ROBOTVIEW_PROPERTY_PAYLOAD_TYPES_H_
#define _ROBOTVIEW_PROPERTY_PAYLOAD_TYPES_H_

#include "comm/RobotCommTypes.h"
#include "core/RobotTypes.h"
#include "model/RobotWorldFloorGrid.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "ui/osg/RobotOsgModelInfo.h"

#include <QMetaType>
#include <QStringList>

#include <memory>

class RobotArmDevice;

struct RobotLogicInstructionData
{
    int index = -1;
    RobotMotionInstruction instruction;
};
Q_DECLARE_METATYPE(RobotLogicInstructionData)

struct RobotFrameInstructionData
{
    int index = -1;
    RobotMotionInstruction instruction;
    RobotArmFrameSet frameSet;
};
Q_DECLARE_METATYPE(RobotFrameInstructionData)

struct RobotCallInstructionData
{
    int index = -1;
    RobotMotionInstruction instruction;
    QStringList programIds;
    QStringList programNames;
};
Q_DECLARE_METATYPE(RobotCallInstructionData)

struct RobotPhysicalEndpointData
{
    RobotPhysicalEndpoint endpoint;
    QStringList sessionNames;
    QStringList sessionIds;
};
Q_DECLARE_METATYPE(RobotPhysicalEndpointData)

struct RobotSignalBindingData
{
    RobotSignalBinding binding;
    QStringList virtualNames;
    QStringList virtualIds;
    QStringList endpointNames;
    QStringList endpointIds;
};
Q_DECLARE_METATYPE(RobotSignalBindingData)

struct RobotVirtualSignalData
{
    RobotVirtualSignal signal;
    QStringList armIds;
    QStringList armNames;
};
Q_DECLARE_METATYPE(RobotVirtualSignalData)

struct RobotOsgModelPreviewData
{
    enum class Kind
    {
        Position = 0,
        Rotation = 1
    };

    Kind kind = Kind::Position;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};
Q_DECLARE_METATYPE(RobotOsgModelPreviewData)

struct RobotArmBasicEndEffectorUpdate
{
    Pose6d poseMeters;
};
Q_DECLARE_METATYPE(RobotArmBasicEndEffectorUpdate)

Q_DECLARE_METATYPE(std::shared_ptr<RobotArmDevice>)

#endif
