#ifndef _ROBOTMESSAGEBUS_MESSAGE_TOPICS_H_
#define _ROBOTMESSAGEBUS_MESSAGE_TOPICS_H_

#include <QLatin1String>
#include <QString>

// 总线 topic 常量。
//
// 分层形如 <域>/<资源>/<对象>/<动作>。
// 通配：'*' 匹配任意单段，'#' 匹配剩余全部段。规则同 RobotMessageBus::topicMatches。
namespace RobotMessageTopics
{
    inline QString propertySelect(const QString& pageId)
    {
        return QLatin1String("property/select/") + pageId;
    }

    inline QString propertyCommit(const QString& pageId)
    {
        return QLatin1String("property/commit/") + pageId;
    }

    inline QString propertyPreview(const QString& pageId)
    {
        return QLatin1String("property/preview/") + pageId;
    }

    inline QString propertySelectAny() { return QStringLiteral("property/select/*"); }
    inline QString propertyCommitAny() { return QStringLiteral("property/commit/*"); }
    inline QString propertyPreviewAny() { return QStringLiteral("property/preview/*"); }

    inline QString armTopic(const QString& armId, const QString& action)
    {
        return QLatin1String("device/arm/") + armId + QLatin1Char('/') + action;
    }
    inline QString armTopicAny(const QString& action)
    {
        return QLatin1String("device/arm/*/") + action;
    }

    inline QLatin1String ArmReady() { return QLatin1String("ready"); }
    inline QLatin1String ArmUpdated() { return QLatin1String("updated"); }
    inline QLatin1String ArmRemoved() { return QLatin1String("removed"); }
    inline QLatin1String ArmSimulationPose() { return QLatin1String("simulationPose"); }
    inline QLatin1String ArmFrameSetChanged() { return QLatin1String("frameSetChanged"); }
    inline QLatin1String ArmJointsEdited() { return QLatin1String("jointsEdited"); }

    inline QString PoseWaypointAdded() { return QStringLiteral("scene/poseWaypoint/added"); }
    inline QString PoseWaypointRemoved() { return QStringLiteral("scene/poseWaypoint/removed"); }
    inline QString PoseWaypointBatchAdded() { return QStringLiteral("scene/poseWaypoint/batchAdded"); }
    inline QString PoseWaypointBatchRemoved() { return QStringLiteral("scene/poseWaypoint/batchRemoved"); }
    inline QString PoseWaypointTransformed() { return QStringLiteral("scene/poseWaypoint/transformed"); }
    inline QString PoseWaypointSelected() { return QStringLiteral("scene/poseWaypoint/selected"); }
    inline QString PoseWaypointActivated() { return QStringLiteral("scene/poseWaypoint/activated"); }
    inline QString ViewportSelectionCleared() { return QStringLiteral("scene/selection/cleared"); }
    inline QString ViewportChanged() { return QStringLiteral("scene/viewport/changed"); }
    inline QString InstructionSelectionCleared() { return QStringLiteral("program/selection/cleared"); }

    inline QString ProgramPlay() { return QStringLiteral("program/playback/play"); }
    inline QString ProgramPause() { return QStringLiteral("program/playback/pause"); }
    inline QString ProgramStop() { return QStringLiteral("program/playback/stop"); }
    inline QString ProgramSpeed() { return QStringLiteral("program/playback/speed"); }
    inline QString ProgramTrajectoryRecording() { return QStringLiteral("program/trajectory/recording"); }
    inline QString ProgramTrajectoryCleared() { return QStringLiteral("program/trajectory/cleared"); }
    inline QString ProgramInstructionUpdated() { return QStringLiteral("program/instruction/updated"); }
    inline QString ProgramFrameUpdated() { return QStringLiteral("program/frame/updated"); }

    inline QString SceneFloorGridUpdated() { return QStringLiteral("scene/floorGrid/updated"); }
    inline QString SceneCadModelUpdated() { return QStringLiteral("scene/cadModel/updated"); }
    inline QString ScenePoseWaypointPropsUpdated() { return QStringLiteral("scene/poseWaypoint/props/updated"); }
    inline QString ScenePoseWaypointUpdated() { return QStringLiteral("scene/poseWaypoint/updated"); }
    inline QString ScenePoseWaypointBatchUpdated() { return QStringLiteral("scene/poseWaypoint/batchUpdated"); }
    inline QString SceneViewportUpdated() { return QStringLiteral("scene/viewport/updated"); }

    inline QString CommandTpAppendPolishingTrajectoryRequest()
    {
        return QStringLiteral("command/tp/appendPolishingTrajectory/request");
    }
    inline QString CommandTpPreviewPathRequest() { return QStringLiteral("command/tp/previewPath/request"); }
    inline QString CommandTpPreviewPathResult() { return QStringLiteral("command/tp/previewPath/result"); }
    inline QString CommandTpCadFeaturePickRequest() { return QStringLiteral("command/tp/cadFeaturePick/request"); }
    inline QString CommandTpCadFeaturePickStop() { return QStringLiteral("command/tp/cadFeaturePick/stop"); }
    inline QString CommandTpCadFeaturePicked() { return QStringLiteral("command/tp/cadFeaturePicked"); }
    inline QString CommandHandEyeClearPointCloudRequest()
    {
        return QStringLiteral("command/handeye/clearPointCloud/request");
    }

    inline QString CommandImportUrdfRequest() { return QStringLiteral("command/import/urdf/request"); }
    inline QString CommandImportUrdfResult() { return QStringLiteral("command/import/urdf/result"); }
    inline QString CommandExportProgramRequest() { return QStringLiteral("command/export/program/request"); }
    inline QString CommandExportProgramResult() { return QStringLiteral("command/export/program/result"); }
    inline QString CommandImportPointCloudRequest() { return QStringLiteral("command/scene/importPointCloud/request"); }
    inline QString CommandImportCadModelRequest() { return QStringLiteral("command/scene/importCadModel/request"); }
    inline QString CommandExportPointCloudRequest() { return QStringLiteral("command/scene/exportPointCloud/request"); }
    inline QString CommandRequestAny() { return QStringLiteral("command/*/*/*"); }

    inline QString DataPointCloudReady() { return QStringLiteral("data/pointcloud/ready"); }
    inline QString DataPointCloudRemoved() { return QStringLiteral("data/pointcloud/removed"); }

    inline QString CommBindingCommit() { return QStringLiteral("comm/binding/commit"); }
    inline QString CommSessionUpdated() { return QStringLiteral("comm/session/updated"); }
    inline QString CommEndpointUpdated() { return QStringLiteral("comm/endpoint/updated"); }
    inline QString CommBindingUpdated() { return QStringLiteral("comm/binding/updated"); }
    inline QString CommVirtualSignalUpdated() { return QStringLiteral("comm/virtualSignal/updated"); }

    inline QString SystemProjectDirty() { return QStringLiteral("system/project/dirty"); }

    inline QString DataDeviceActivated() { return QStringLiteral("data/device/activated"); }
    inline QString DataDeviceDeleteRequested() { return QStringLiteral("data/device/deleteRequested"); }
}

#endif
