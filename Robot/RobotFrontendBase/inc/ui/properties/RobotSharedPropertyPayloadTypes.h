#ifndef _ROBOTFRONTENDBASE_SHARED_PROPERTY_PAYLOAD_TYPES_H_

#define _ROBOTFRONTENDBASE_SHARED_PROPERTY_PAYLOAD_TYPES_H_



#include "comm/RobotCommTypes.h"

#include "core/RobotTypes.h"

#include "model/RobotWorldFloorGrid.h"

#include "simulation/RobotArmFrameSet.h"

#include "simulation/RobotMotionInstruction.h"



#include <QMetaType>

#include <QStringList>



#include <memory>

#include <vector>



class RobotArmDevice;



// 跨模块共享的属性载荷结构。

//

// 这些结构是「属性页词汇表」：生产方（设备库等功能模块）与消费方（三维预览的属性页）

// 分属不同功能库，按项目规则不得互相 include，因此定义必须落在共同的前端基础库。

// 依赖 OSG 的载荷不在此处，见 RobotModelViewer 的 RobotPropertyPayloadTypes.h。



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



struct RobotArmBasicEndEffectorUpdate

{

    Pose6d poseMm;

};

Q_DECLARE_METATYPE(RobotArmBasicEndEffectorUpdate)



// Tier 2 句柄的替代表示。

//

// 上总线的载荷必须可序列化，直接传 std::shared_ptr<RobotArmDevice> 会同时挡住

// 录制回放与跨进程。改为只传 ID 与修订号，接收方按 ID 从 RobotDeviceRegistry 取对象；

// revision 用于接收方判断「对象已变」，回放时据此识别陈旧快照。

struct RobotArmDeviceRef

{

    QString armId;

    QString armName;

    quint64 revision = 0;



    bool isValid() const { return !armId.isEmpty(); }

};

Q_DECLARE_METATYPE(RobotArmDeviceRef)



/// 机械臂就绪与更新。随消息带上坐标系集合，接收方不必回调发布方索取状态。

struct RobotArmDeviceState

{

    RobotArmDeviceRef arm;

    RobotArmFrameSet frameSet;

};

Q_DECLARE_METATYPE(RobotArmDeviceState)



/// 仿真位姿与关节编辑。关节值是 std::vector<double>，属 Tier 1，故这条高频路径也可录制。

struct RobotArmJointState

{

    RobotArmDeviceRef arm;

    std::vector<double> jointValues;

    RobotArmFrameSet frameSet;

};

Q_DECLARE_METATYPE(RobotArmJointState)



/// 点位增删。位姿是值类型，整条链路无句柄。

struct RobotPoseWaypointData

{

    QString id;

    QString name;

    Pose6d poseMm;

    QString armId;

};

Q_DECLARE_METATYPE(RobotPoseWaypointData)



/// 一条打磨轨迹的全部点位。approach/machining/retract 保持分组，便于一次撤销。

struct RobotPoseWaypointBatch

{

    std::vector<RobotPoseWaypointData> approach;

    std::vector<RobotPoseWaypointData> machining;

    std::vector<RobotPoseWaypointData> retract;

    bool remove = false;



    std::vector<RobotPoseWaypointData> all() const

    {

        std::vector<RobotPoseWaypointData> waypoints;

        waypoints.reserve(approach.size() + machining.size() + retract.size());

        waypoints.insert(waypoints.end(), approach.begin(), approach.end());

        waypoints.insert(waypoints.end(), machining.begin(), machining.end());

        waypoints.insert(waypoints.end(), retract.begin(), retract.end());

        return waypoints;

    }

};

Q_DECLARE_METATYPE(RobotPoseWaypointBatch)



Q_DECLARE_METATYPE(std::shared_ptr<RobotArmDevice>)



#endif

