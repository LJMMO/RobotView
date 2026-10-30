#include "msg/RobotUndoKeyHelper.h"



namespace

{

QString instructionTargetKey(const QString& contextArmId, int index)

{

    return contextArmId.isEmpty()

        ? QStringLiteral(":%1").arg(index)

        : QStringLiteral("%1:%2").arg(contextArmId, QString::number(index));

}

}



QString RobotUndoKeyHelper::targetKeyForPropertyCommit(

    const RobotPropertyPayload& payload,

    const QString& contextArmId)

{

    const QString& pageId = payload.pageId();



    if (pageId == RobotPropertyPageIds::FloorGrid || pageId == RobotPropertyPageIds::CadModel)

    {

        return QStringLiteral("singleton");

    }



    if (pageId == RobotPropertyPageIds::LogicInstruction)

    {

        RobotLogicInstructionData data;

        if (payload.tryGet(data))

        {

            return instructionTargetKey(contextArmId, data.index);

        }

    }

    if (pageId == RobotPropertyPageIds::CallInstruction)

    {

        RobotCallInstructionData data;

        if (payload.tryGet(data))

        {

            return instructionTargetKey(contextArmId, data.index);

        }

    }

    if (pageId == RobotPropertyPageIds::FrameInstruction)

    {

        RobotFrameInstructionData data;

        if (payload.tryGet(data))

        {

            return instructionTargetKey(contextArmId, data.index);

        }

    }

    if (pageId == RobotPropertyPageIds::ArmFrame)

    {

        RobotArmFrameEntry entry;

        if (payload.tryGet(entry))

        {

            return contextArmId.isEmpty()

                ? entry.id

                : QStringLiteral("%1:%2").arg(contextArmId, entry.id);

        }

    }

    if (pageId == RobotPropertyPageIds::CommSession)

    {

        RobotCommSession session;

        if (payload.tryGet(session))

        {

            return session.id;

        }

    }

    if (pageId == RobotPropertyPageIds::PhysicalEndpoint)

    {

        RobotPhysicalEndpoint endpoint;

        if (payload.tryGet(endpoint))

        {

            return endpoint.id;

        }

    }

    if (pageId == RobotPropertyPageIds::SignalBinding)

    {

        RobotSignalBinding binding;

        if (payload.tryGet(binding))

        {

            return binding.id;

        }

    }

    if (pageId == RobotPropertyPageIds::VirtualSignal)

    {

        RobotVirtualSignalData data;

        if (payload.tryGet(data))

        {

            return data.signal.id;

        }

    }

    if (pageId == RobotPropertyPageIds::PoseWaypoint)

    {

        RobotPoseWaypointData data;

        if (payload.tryGet(data))

        {

            return data.id;

        }

    }



    return pageId;

}



QString RobotUndoKeyHelper::mergeKeyForPropertyCommit(

    const RobotPropertyPayload& payload,

    const QString& contextArmId)

{

    return payload.pageId() + QLatin1Char('|') + targetKeyForPropertyCommit(payload, contextArmId);

}



QString RobotUndoKeyHelper::descriptionForPropertyCommit(const RobotPropertyPayload& payload)

{

    const QString& pageId = payload.pageId();

    if (pageId == RobotPropertyPageIds::FloorGrid)

    {

        return QStringLiteral("编辑地板网格");

    }

    if (pageId == RobotPropertyPageIds::CadModel)

    {

        return QStringLiteral("编辑 CAD 模型");

    }

    if (pageId == RobotPropertyPageIds::LogicInstruction)

    {

        return QStringLiteral("编辑逻辑指令");

    }

    if (pageId == RobotPropertyPageIds::CallInstruction)

    {

        return QStringLiteral("编辑调用指令");

    }

    if (pageId == RobotPropertyPageIds::FrameInstruction)

    {

        return QStringLiteral("编辑坐标系指令");

    }

    if (pageId == RobotPropertyPageIds::ArmFrame)

    {

        return QStringLiteral("编辑机械臂坐标系");

    }

    if (pageId == RobotPropertyPageIds::CommSession)

    {

        return QStringLiteral("编辑通讯会话");

    }

    if (pageId == RobotPropertyPageIds::PhysicalEndpoint)

    {

        return QStringLiteral("编辑物理端点");

    }

    if (pageId == RobotPropertyPageIds::SignalBinding)

    {

        return QStringLiteral("编辑信号绑定");

    }

    if (pageId == RobotPropertyPageIds::VirtualSignal)

    {

        return QStringLiteral("编辑虚拟信号");

    }

    if (pageId == RobotPropertyPageIds::PoseWaypoint)

    {

        return QStringLiteral("编辑运动点位");

    }

    return QStringLiteral("编辑属性");

}

