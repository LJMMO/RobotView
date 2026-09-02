#ifndef _ROBOTKINEMATICS_ARM_DEVICE_H_
#define _ROBOTKINEMATICS_ARM_DEVICE_H_
#include "RobotExport.h"

#include "device/RobotDevice.h"
#include "core/RobotTransform3d.h"
#include "kinematics/RobotDhJoint.h"
#include "kinematics/RobotDhKinematics.h"
#include "kinematics/RobotUrdfJoint.h"
#include "model/RobotArmLinkVisual.h"

#include <memory>
#include <mutex>
#include <vector>

#include <QHash>
#include <QJsonObject>

class RobotRobWorkArmModel;

enum class RobotArmIkMode
{
    AnalyticalFirst = 0,
    NumericalOnly
};

enum class RobotArmKinematicsModel
{
    Dh = 0,
    Urdf
};

class ROBOTKINEMATICS_API RobotArmDevice : public RobotDevice
{
public:
    RobotArmDevice();

    RobotDeviceType deviceType() const override;
    QString deviceTypeLabel() const override;

    const std::vector<RobotDhJoint>& joints() const { return joints_; }
    std::vector<RobotDhJoint>& joints() { return joints_; }
    const std::vector<RobotUrdfJoint>& urdfJoints() const { return urdfJoints_; }
    // URDF 场景树：含 fixed 关节，origin 不合并，供 OSG 按 link 树构建。
    const std::vector<RobotUrdfJoint>& urdfSceneJoints() const { return urdfSceneJoints_; }
    const std::vector<double>& jointValues() const { return jointValues_; }
    const std::vector<RobotArmLinkVisual>& linkVisuals() const { return linkVisuals_; }
    std::vector<RobotArmLinkVisual>& linkVisuals() { return linkVisuals_; }

    RobotArmKinematicsModel kinematicsModel() const { return kinematicsModel_; }
    bool usesUrdfKinematics() const { return kinematicsModel_ == RobotArmKinematicsModel::Urdf; }

    RobotArmIkMode ikMode() const { return ikMode_; }
    void setIkMode(RobotArmIkMode mode) { ikMode_ = mode; }

    RobotTransform3d baseTransformInWorld() const { return baseTransformInWorld_; }
    void setBaseTransformInWorld(const RobotTransform3d& transform);

    bool handEyeAlignmentEnabled() const { return handEyeAlignmentEnabled_; }
    void setHandEyeAlignmentEnabled(bool enabled) { handEyeAlignmentEnabled_ = enabled; }

    void setJoints(const std::vector<RobotDhJoint>& joints);
    void setUrdfJoints(const std::vector<RobotUrdfJoint>& joints);
    void setUrdfSceneJoints(const std::vector<RobotUrdfJoint>& sceneJoints);
    void setLinkVisuals(const std::vector<RobotArmLinkVisual>& visuals);
    void setBaseLinkVisual(const RobotArmLinkVisual& visual);
    const RobotArmLinkVisual& baseLinkVisual() const { return baseLinkVisual_; }
    void setUrdfSceneLinks(
        const QString& rootLinkName,
        const QHash<QString, RobotArmLinkVisual>& linkVisualsByName);
    QString urdfRootLinkName() const { return urdfRootLinkName_; }
    const QHash<QString, RobotArmLinkVisual>& urdfLinkVisuals() const { return urdfLinkVisuals_; }
    void setJointValues(const std::vector<double>& values);
    void setJointValue(int index, double value);
    /// 刚导入/刚构建模型时的关节姿态（通常为零位）。
    const std::vector<double>& importedJointValues() const { return importedJointValues_; }
    void restoreImportedJointValues();

    RobotKinematicsResult computeForwardKinematics() const;
    /// interactive=true：实时拖动用（更快、精度略松）。
    /// @param targetPose 基座下法兰位姿；UF/TCP 目标请先经 RobotArmFrameKinematics 转换。
    bool computeInverseKinematics(
        const RobotTransform3d& targetPose,
        QString* errorMessage = nullptr,
        bool interactive = false);

    RobotTransform3d worldTransform() const;
    std::vector<RobotTransform3d> worldLinkTransforms() const;

    /// 基座下法兰位姿（URDF 末端连杆）；用户可见 TCP 请用 RobotArmFrameKinematics::activeToolTcpInBase。
    Pose6d endEffectorPose() const;
    const std::vector<RobotTransform3d>& linkTransforms() const { return linkTransforms_; }

    size_t actuatedJointCount() const;
    QString jointNameAt(size_t index) const;
    double jointMinLimitAt(size_t index) const;
    double jointMaxLimitAt(size_t index) const;
    bool jointIsPrismaticAt(size_t index) const;

    void refreshKinematics();

    void ensureRobWorkModel() const;

    bool hasRobWorkModel() const;
    std::shared_ptr<RobotRobWorkArmModel> robWorkModel() const { return robWorkModel_; }
    /// 最近一次 RobWork 模型构建结果说明（成功/失败原因），供日志面板输出。
    QString robWorkModelStatus() const { return robWorkModelStatus_; }

    static std::shared_ptr<RobotArmDevice> createDemoSixAxis();

    /// 运行时状态 JSON（id/name/sourcePath/关节/基座/IK 等），供 .jun 与消息录制复用。
    QJsonObject toJson() const;
    /// 把 JSON 中的运行时字段写回已导入的模型；不含 URDF 几何，调用方须先完成导入。
    void applyStateFromJson(const QJsonObject& object);

private:
    void rebuildRobWorkModel();

    mutable bool robWorkModelDirty_ = true;
    bool tryRobWorkForward(RobotKinematicsResult& result) const;
    bool tryRobWorkInverse(
        const RobotTransform3d& targetPose,
        QString* errorMessage,
        bool interactive = false);

    std::vector<RobotDhJoint> joints_;
    std::vector<RobotUrdfJoint> urdfJoints_;
    std::vector<RobotUrdfJoint> urdfSceneJoints_;
    std::vector<RobotArmLinkVisual> linkVisuals_;
    RobotArmLinkVisual baseLinkVisual_;
    QString urdfRootLinkName_;
    QHash<QString, RobotArmLinkVisual> urdfLinkVisuals_;
    std::vector<double> jointValues_;
    std::vector<double> importedJointValues_;
    std::vector<RobotTransform3d> linkTransforms_;
    RobotTransform3d endEffector_;
    RobotTransform3d baseTransformInWorld_ = RobotTransform3d::identity();
    RobotArmKinematicsModel kinematicsModel_ = RobotArmKinematicsModel::Dh;
    RobotArmIkMode ikMode_ = RobotArmIkMode::AnalyticalFirst;
    bool handEyeAlignmentEnabled_ = false;
    mutable std::mutex jointMutex_;
    std::shared_ptr<RobotRobWorkArmModel> robWorkModel_;
    QString robWorkModelStatus_;
};

#endif // _ROBOTKINEMATICS_ARM_DEVICE_H_
