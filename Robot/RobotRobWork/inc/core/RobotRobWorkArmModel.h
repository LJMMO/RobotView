#ifndef ROBOT_ROBWORK_ARM_MODEL_H_
#define ROBOT_ROBWORK_ARM_MODEL_H_

#include "RobotExport.h"
#include "core/RobotRobWorkJointSpec.h"

#include <memory>
#include <vector>

/// Owns a RobWork WorkCell + SerialDevice built from a joint chain (URDF-style).
/// Provides FK / IK and RobWork 标准轨迹：P2P / Linear / Circular。
class ROBOTROBWORK_API RobotRobWorkArmModel
{
public:
    RobotRobWorkArmModel();
    ~RobotRobWorkArmModel();

    RobotRobWorkArmModel(const RobotRobWorkArmModel&) = delete;
    RobotRobWorkArmModel& operator=(const RobotRobWorkArmModel&) = delete;

    bool isReady() const;
    size_t dof() const;
    QString deviceName() const;

    bool buildFromJoints(
        const std::vector<RobotRobWorkJointSpec>& joints,
        const QString& deviceName,
        QString* errorMessage = nullptr);

    void clear();

    std::vector<double> jointValues() const;
    bool setJointValues(const std::vector<double>& values, QString* errorMessage = nullptr);

    RobotRobWorkFkResult forwardKinematics(const std::vector<double>& values) const;
    /// interactive=true 时放宽收敛、减少迭代，供末端拖动等实时交互。
    bool inverseKinematics(
        const RobotTransform3d& targetBaseTend,
        const std::vector<double>& seedValues,
        std::vector<double>& outValues,
        QString* errorMessage = nullptr,
        bool interactive = false) const;

    /// RobWork MotionType::P2P — 关节空间 LinearInterpolator。
    bool planP2P(
        const std::vector<double>& qStart,
        const std::vector<double>& qGoal,
        double durationSec,
        RobotRobWorkQTrajectory& outTrajectory,
        QString* errorMessage = nullptr) const;

    /// RobWork MotionType::Linear — CartesianLinearInterpolator + IK（法兰空间）。
    bool planLinear(
        const RobotTransform3d& startBaseTend,
        const RobotTransform3d& goalBaseTend,
        const std::vector<double>& seedValues,
        double durationSec,
        RobotRobWorkQTrajectory& outTrajectory,
        QString* errorMessage = nullptr) const;

    /// LIN：基座 TCP 空间直线插值，每点转换到法兰后 IK（UT 含旋转时保证 TCP 过点）。
    bool planLinearTcp(
        const RobotTransform3d& startBaseTcp,
        const RobotTransform3d& goalBaseTcp,
        const RobotTransform3d& flangeToolTransform,
        const std::vector<double>& seedValues,
        double durationSec,
        RobotRobWorkQTrajectory& outTrajectory,
        QString* errorMessage = nullptr) const;

    /// CIRC：基座 TCP 空间圆弧插值，每点转换到法兰后 IK（UT 含旋转时保证 TCP 过点）。
    bool planCircularTcp(
        const RobotTransform3d& startBaseTcp,
        const RobotTransform3d& viaBaseTcp,
        const RobotTransform3d& goalBaseTcp,
        const RobotTransform3d& flangeToolTransform,
        const std::vector<double>& seedValues,
        double durationSec,
        RobotRobWorkQTrajectory& outTrajectory,
        QString* errorMessage = nullptr) const;

    /// Circular：RobWork CircularInterpolator（经中间点定方向）+ 姿态插值 + 整段逐点 IK。
    bool planCircular(
        const RobotTransform3d& startBaseTend,
        const RobotTransform3d& viaBaseTend,
        const RobotTransform3d& goalBaseTend,
        const std::vector<double>& seedValues,
        double durationSec,
        RobotRobWorkQTrajectory& outTrajectory,
        QString* errorMessage = nullptr) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#endif // ROBOT_ROBWORK_ARM_MODEL_H_
