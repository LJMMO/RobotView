#include "device/RobotArmDevice.h"

#include "app/RobotAppPaths.h"
#include "core/RobotRobWorkArmModel.h"
#include "core/RobotRobWorkJointSpec.h"
#include "core/RobotRobWorkRuntime.h"
#include "core/RobotTransform3d.h"
#include "io/RobotArmImporter.h"
#include "io/RobotJunProject.h"
#include "kinematics/RobotSixAxisAnalyticalIk.h"
#include "kinematics/RobotUrdfKinematics.h"

#include <algorithm>
#include <cmath>

#include <QJsonArray>

RobotArmDevice::RobotArmDevice()
{
    setName(QStringLiteral("机械臂"));
}

RobotDeviceType RobotArmDevice::deviceType() const
{
    return RobotDeviceType::Arm;
}

QString RobotArmDevice::deviceTypeLabel() const
{
    return robotDeviceTypeLabel(RobotDeviceType::Arm);
}

void RobotArmDevice::setBaseTransformInWorld(const RobotTransform3d& transform)
{
    baseTransformInWorld_ = transform;
}

void RobotArmDevice::setJoints(const std::vector<RobotDhJoint>& joints)
{
    joints_ = joints;
    urdfJoints_.clear();
    baseLinkVisual_ = RobotArmLinkVisual{};
    kinematicsModel_ = RobotArmKinematicsModel::Dh;
    jointValues_.assign(joints_.size(), 0.0);
    importedJointValues_ = jointValues_;
    if (linkVisuals_.size() != joints_.size())
    {
        linkVisuals_.assign(joints_.size(), RobotArmLinkVisual{});
    }
    robWorkModelDirty_ = true;
    refreshKinematics();
}

void RobotArmDevice::setUrdfJoints(const std::vector<RobotUrdfJoint>& joints)
{
    urdfJoints_ = joints;
    kinematicsModel_ = RobotArmKinematicsModel::Urdf;
    joints_.clear();
    jointValues_.assign(urdfJoints_.size(), 0.0);
    importedJointValues_ = jointValues_;
    if (linkVisuals_.size() != urdfJoints_.size())
    {
        linkVisuals_.assign(urdfJoints_.size(), RobotArmLinkVisual{});
    }
    robWorkModelDirty_ = true;
    refreshKinematics();
}

void RobotArmDevice::setUrdfSceneJoints(const std::vector<RobotUrdfJoint>& sceneJoints)
{
    urdfSceneJoints_ = sceneJoints;
}

void RobotArmDevice::setBaseLinkVisual(const RobotArmLinkVisual& visual)
{
    baseLinkVisual_ = visual;
}

void RobotArmDevice::setUrdfSceneLinks(
    const QString& rootLinkName,
    const QHash<QString, RobotArmLinkVisual>& linkVisualsByName)
{
    urdfRootLinkName_ = rootLinkName;
    urdfLinkVisuals_ = linkVisualsByName;
    if (!rootLinkName.isEmpty() && urdfLinkVisuals_.contains(rootLinkName))
    {
        baseLinkVisual_ = urdfLinkVisuals_.value(rootLinkName);
    }
}
void RobotArmDevice::setLinkVisuals(const std::vector<RobotArmLinkVisual>& visuals)
{
    linkVisuals_ = visuals;
    if (linkVisuals_.size() < joints_.size())
    {
        linkVisuals_.resize(joints_.size());
    }
}

void RobotArmDevice::setJointValues(const std::vector<double>& values)
{
    {
        std::lock_guard<std::mutex> guard(jointMutex_);
        jointValues_ = values;
        const size_t expectedCount = usesUrdfKinematics() ? urdfJoints_.size() : joints_.size();
        if (jointValues_.size() != expectedCount)
        {
            jointValues_.resize(expectedCount, 0.0);
        }
        if (usesUrdfKinematics())
        {
            for (size_t index = 0; index < urdfJoints_.size() && index < jointValues_.size(); ++index)
            {
                if (urdfJoints_[index].type == RobotUrdfJointType::Continuous)
                {
                    continue;
                }
                jointValues_[index] = std::max(
                    urdfJoints_[index].minLimit,
                    std::min(urdfJoints_[index].maxLimit, jointValues_[index]));
            }
        }
        else
        {
            for (size_t index = 0; index < joints_.size() && index < jointValues_.size(); ++index)
            {
                jointValues_[index] = std::max(
                    joints_[index].minLimit,
                    std::min(joints_[index].maxLimit, jointValues_[index]));
            }
        }
    }
    refreshKinematics();
}

void RobotArmDevice::restoreImportedJointValues()
{
    if (importedJointValues_.empty())
    {
        const size_t expectedCount = usesUrdfKinematics() ? urdfJoints_.size() : joints_.size();
        setJointValues(std::vector<double>(expectedCount, 0.0));
        return;
    }
    setJointValues(importedJointValues_);
}

void RobotArmDevice::setJointValue(int index, double value)
{
    {
        std::lock_guard<std::mutex> guard(jointMutex_);
        const size_t expectedCount = usesUrdfKinematics() ? urdfJoints_.size() : joints_.size();
        if (index < 0 || static_cast<size_t>(index) >= expectedCount)
        {
            return;
        }
        if (usesUrdfKinematics())
        {
            const RobotUrdfJoint& joint = urdfJoints_[static_cast<size_t>(index)];
            if (joint.type != RobotUrdfJointType::Continuous)
            {
                value = std::max(joint.minLimit, std::min(joint.maxLimit, value));
            }
        }
        else
        {
            value = std::max(
                joints_[static_cast<size_t>(index)].minLimit,
                std::min(joints_[static_cast<size_t>(index)].maxLimit, value));
        }
        jointValues_[static_cast<size_t>(index)] = value;
    }
    refreshKinematics();
}

void RobotArmDevice::ensureRobWorkModel() const
{
    if (!robWorkModelDirty_ && robWorkModel_ && robWorkModel_->isReady())
    {
        return;
    }
    const_cast<RobotArmDevice*>(this)->rebuildRobWorkModel();
    robWorkModelDirty_ = false;
}

void RobotArmDevice::rebuildRobWorkModel()
{
    robWorkModel_.reset();
    robWorkModelStatus_.clear();

    // RobWork SerialDevice joint transform is origin * Rz/Tz(q), matching URDF.
    // Classic DH joint product order differs, so DH models keep the in-house solver.
    if (!robotRobWorkIsAvailable())
    {
        robWorkModelStatus_ = QStringLiteral(
            "RobWork 模型未构建: RobWork SDK 不可用（未链接或未部署）");
        return;
    }
    if (!usesUrdfKinematics())
    {
        robWorkModelStatus_ = QStringLiteral(
            "RobWork 模型未构建: 当前为 DH 模型，仅 URDF 臂使用 RobWork");
        return;
    }
    if (urdfJoints_.empty())
    {
        robWorkModelStatus_ = QStringLiteral(
            "RobWork 模型未构建: URDF 可动关节为空");
        return;
    }

    std::vector<RobotRobWorkJointSpec> specs;
    specs.reserve(urdfJoints_.size());
    for (const RobotUrdfJoint& joint : urdfJoints_)
    {
        if (!joint.isActuated())
        {
            continue;
        }
        RobotRobWorkJointSpec spec;
        spec.name = joint.name;
        spec.origin = joint.origin;
        spec.axis = joint.axis;
        spec.minLimit = joint.minLimit;
        spec.maxLimit = joint.maxLimit;
        spec.velocityLimit = joint.velocityLimit;
        switch (joint.type)
        {
        case RobotUrdfJointType::Prismatic:
            spec.kind = RobotRobWorkJointKind::Prismatic;
            break;
        case RobotUrdfJointType::Continuous:
            spec.kind = RobotRobWorkJointKind::Continuous;
            break;
        case RobotUrdfJointType::Revolute:
        default:
            spec.kind = RobotRobWorkJointKind::Revolute;
            break;
        }
        specs.push_back(spec);
    }

    if (specs.empty())
    {
        robWorkModelStatus_ = QStringLiteral(
            "RobWork 模型未构建: 无有效可动关节");
        return;
    }

    auto model = std::make_shared<RobotRobWorkArmModel>();
    QString error;
    if (!model->buildFromJoints(specs, name(), &error))
    {
        robWorkModel_.reset();
        robWorkModelStatus_ = QStringLiteral("RobWork 模型构建失败: %1")
            .arg(error.isEmpty() ? QStringLiteral("未知错误") : error);
        return;
    }
    robWorkModel_ = std::move(model);
    robWorkModelStatus_ = QStringLiteral(
        "RobWork 模型构建成功: 臂=%1, 自由度=%2, 关节数=%3")
        .arg(name())
        .arg(robWorkModel_->dof())
        .arg(specs.size());
}

bool RobotArmDevice::hasRobWorkModel() const
{
    ensureRobWorkModel();
    return robWorkModel_ && robWorkModel_->isReady();
}

bool RobotArmDevice::tryRobWorkForward(RobotKinematicsResult& result) const
{
    if (!hasRobWorkModel())
    {
        return false;
    }
    const RobotRobWorkFkResult fk = robWorkModel_->forwardKinematics(jointValues_);
    if (!fk.success)
    {
        result.success = false;
        result.message = fk.message;
        return false;
    }
    result.success = true;
    result.endEffector = fk.endEffector;
    result.linkTransforms = fk.linkTransforms;
    return true;
}

bool RobotArmDevice::tryRobWorkInverse(
    const RobotTransform3d& targetPose,
    QString* errorMessage,
    bool interactive)
{
    if (!hasRobWorkModel())
    {
        return false;
    }
    std::vector<double> solved;
    if (!robWorkModel_->inverseKinematics(
            targetPose, jointValues_, solved, errorMessage, interactive))
    {
        return false;
    }
    setJointValues(solved);
    return true;
}

RobotKinematicsResult RobotArmDevice::computeForwardKinematics() const
{
    std::vector<double> values;
    {
        std::lock_guard<std::mutex> guard(jointMutex_);
        values = jointValues_;
    }

    RobotKinematicsResult result;
    if (tryRobWorkForward(result))
    {
        return result;
    }
    if (usesUrdfKinematics())
    {
        return RobotUrdfKinematics::forwardKinematics(urdfJoints_, values);
    }
    return RobotDhKinematics::forwardKinematics(joints_, values);
}

bool RobotArmDevice::computeInverseKinematics(
    const RobotTransform3d& targetPose,
    QString* errorMessage,
    bool interactive)
{
    if (tryRobWorkInverse(targetPose, errorMessage, interactive))
    {
        return true;
    }

    if (usesUrdfKinematics())
    {
        std::vector<double> solved;
        if (!RobotUrdfKinematics::inverseKinematics(
                urdfJoints_,
                jointValues_,
                targetPose,
                solved,
                errorMessage))
        {
            return false;
        }
        setJointValues(solved);
        return true;
    }

    std::vector<double> solved;
    QString analyticalError;
    if (ikMode_ != RobotArmIkMode::NumericalOnly &&
        RobotSixAxisAnalyticalIk::isSupported(joints_) &&
        RobotSixAxisAnalyticalIk::solve(
            joints_,
            jointValues_,
            targetPose,
            solved,
            &analyticalError))
    {
        setJointValues(solved);
        return true;
    }

    if (ikMode_ == RobotArmIkMode::NumericalOnly ||
        !RobotDhKinematics::inverseKinematics(
            joints_,
            jointValues_,
            targetPose,
            solved,
            errorMessage))
    {
        if (errorMessage && errorMessage->isEmpty() && !analyticalError.isEmpty())
        {
            *errorMessage = analyticalError;
        }
        return false;
    }
    setJointValues(solved);
    return true;
}

Pose6d RobotArmDevice::endEffectorPose() const
{
    return endEffector_.toPose();
}

RobotTransform3d RobotArmDevice::worldTransform() const
{
    return baseTransformInWorld_.multiply(endEffector_);
}

std::vector<RobotTransform3d> RobotArmDevice::worldLinkTransforms() const
{
    std::vector<RobotTransform3d> worldTransforms;
    worldTransforms.reserve(linkTransforms_.size());
    for (const RobotTransform3d& linkTransform : linkTransforms_)
    {
        worldTransforms.push_back(baseTransformInWorld_.multiply(linkTransform));
    }
    return worldTransforms;
}

void RobotArmDevice::refreshKinematics()
{
    const RobotKinematicsResult result = computeForwardKinematics();
    if (result.success)
    {
        endEffector_ = result.endEffector;
        linkTransforms_ = result.linkTransforms;
    }
    else
    {
        endEffector_ = RobotTransform3d::identity();
        linkTransforms_.clear();
    }
}

size_t RobotArmDevice::actuatedJointCount() const
{
    return usesUrdfKinematics() ? urdfJoints_.size() : joints_.size();
}

QString RobotArmDevice::jointNameAt(size_t index) const
{
    if (usesUrdfKinematics())
    {
        return index < urdfJoints_.size() ? urdfJoints_[index].name : QString();
    }
    return index < joints_.size() ? joints_[index].name : QString();
}

double RobotArmDevice::jointMinLimitAt(size_t index) const
{
    if (usesUrdfKinematics())
    {
        return index < urdfJoints_.size() ? urdfJoints_[index].minLimit : 0.0;
    }
    return index < joints_.size() ? joints_[index].minLimit : 0.0;
}

double RobotArmDevice::jointMaxLimitAt(size_t index) const
{
    if (usesUrdfKinematics())
    {
        return index < urdfJoints_.size() ? urdfJoints_[index].maxLimit : 0.0;
    }
    return index < joints_.size() ? joints_[index].maxLimit : 0.0;
}

bool RobotArmDevice::jointIsPrismaticAt(size_t index) const
{
    if (usesUrdfKinematics())
    {
        return index < urdfJoints_.size() &&
               urdfJoints_[index].type == RobotUrdfJointType::Prismatic;
    }
    return index < joints_.size() && joints_[index].type == RobotJointType::Prismatic;
}

QJsonObject RobotArmDevice::toJson() const
{
    QJsonObject object;
    object.insert(QStringLiteral("id"), id());
    object.insert(QStringLiteral("name"), name());
    object.insert(QStringLiteral("sourcePath"), sourcePath());
    object.insert(QStringLiteral("ikMode"), static_cast<int>(ikMode_));
    object.insert(QStringLiteral("handEyeAlignment"), handEyeAlignmentEnabled());
    object.insert(
        QStringLiteral("baseTransform"),
        robotJunTransformToJson(baseTransformInWorld()));

    QJsonArray jointArray;
    {
        std::lock_guard<std::mutex> guard(jointMutex_);
        for (const double value : jointValues_)
        {
            jointArray.append(value);
        }
    }
    object.insert(QStringLiteral("jointValues"), jointArray);
    return object;
}

void RobotArmDevice::applyStateFromJson(const QJsonObject& object)
{
    if (object.contains(QStringLiteral("name")))
    {
        setName(object.value(QStringLiteral("name")).toString());
    }
    if (object.contains(QStringLiteral("sourcePath")))
    {
        setSourcePath(object.value(QStringLiteral("sourcePath")).toString());
    }
    if (object.contains(QStringLiteral("baseTransform")))
    {
        setBaseTransformInWorld(
            robotJunTransformFromJson(object.value(QStringLiteral("baseTransform")).toArray()));
    }
    if (object.contains(QStringLiteral("ikMode")))
    {
        setIkMode(static_cast<RobotArmIkMode>(
            object.value(QStringLiteral("ikMode")).toInt(static_cast<int>(RobotArmIkMode::AnalyticalFirst))));
    }
    if (object.contains(QStringLiteral("handEyeAlignment")))
    {
        setHandEyeAlignmentEnabled(object.value(QStringLiteral("handEyeAlignment")).toBool());
    }
    if (object.contains(QStringLiteral("jointValues")))
    {
        const QJsonArray array = object.value(QStringLiteral("jointValues")).toArray();
        std::vector<double> values;
        values.reserve(static_cast<size_t>(array.size()));
        for (const QJsonValue& value : array)
        {
            values.push_back(value.toDouble());
        }
        if (!values.empty())
        {
            setJointValues(values);
        }
    }
}

std::shared_ptr<RobotArmDevice> RobotArmDevice::createDemoSixAxis()
{
    const QString urdfPath = RobotAppPaths::defaultDemoSixAxisUrdfPath();
    std::shared_ptr<RobotArmDevice> arm;
    QString error;
    if (RobotArmImporter::importFromUrdfFile(urdfPath, arm, &error))
    {
        arm->setName(QStringLiteral("Demo 6DOF"));
        return arm;
    }

    auto fallback = std::make_shared<RobotArmDevice>();
    fallback->setName(QStringLiteral("Demo 6DOF"));
    // DH 回退：a/d/lengthVisual 为毫米。
    fallback->setJoints({
        {QStringLiteral("J1"), RobotJointType::Revolute, 150.0, 0.0, MathUtils::kPi / 2.0, 0.0, -MathUtils::kPi, MathUtils::kPi, 1.0, 100.0},
        {QStringLiteral("J2"), RobotJointType::Revolute, 0.0, 300.0, 0.0, 0.0, -MathUtils::kPi, MathUtils::kPi, 1.0, 300.0},
        {QStringLiteral("J3"), RobotJointType::Revolute, 0.0, 250.0, 0.0, 0.0, -MathUtils::kPi, MathUtils::kPi, 1.0, 250.0},
        {QStringLiteral("J4"), RobotJointType::Revolute, 220.0, 0.0, MathUtils::kPi / 2.0, 0.0, -MathUtils::kPi, MathUtils::kPi, 1.5, 80.0},
        {QStringLiteral("J5"), RobotJointType::Revolute, 0.0, 0.0, -MathUtils::kPi / 2.0, 0.0, -MathUtils::kPi, MathUtils::kPi, 1.5, 60.0},
        {QStringLiteral("J6"), RobotJointType::Revolute, 80.0, 0.0, 0.0, 0.0, -MathUtils::kPi, MathUtils::kPi, 2.0, 50.0},
    });
    return fallback;
}