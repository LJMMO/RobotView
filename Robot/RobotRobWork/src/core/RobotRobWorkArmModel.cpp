#include "core/RobotRobWorkArmModel.h"

#include "core/RobotRobWorkRuntime.h"
#include "core/RobotTransform3d.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#if defined(ROBOT_HAS_ROBWORK)
#  include <rw/core/Ptr.hpp>
#  include <rw/invkin/JacobianIKSolver.hpp>
#  include <rw/kinematics/FixedFrame.hpp>
#  include <rw/kinematics/Kinematics.hpp>
#  include <rw/kinematics/State.hpp>
#  include <rw/math/Q.hpp>
#  include <rw/math/Rotation3D.hpp>
#  include <rw/math/Transform3D.hpp>
#  include <rw/math/Vector3D.hpp>
#  include <rw/models/Joint.hpp>
#  include <rw/models/PrismaticJoint.hpp>
#  include <rw/models/RevoluteJoint.hpp>
#  include <rw/models/SerialDevice.hpp>
#  include <rw/models/WorkCell.hpp>
#  include <rw/trajectory/CircularInterpolator.hpp>
#  include <rw/trajectory/LinearInterpolator.hpp>
#endif

namespace
{
#if defined(ROBOT_HAS_ROBWORK)
    using rw::core::ownedPtr;
    using rw::math::Q;
    using rw::math::Rotation3D;
    using rw::math::Transform3D;
    using rw::math::Vector3D;

    Vector3D<> normalizeAxis(const std::array<double, 3>& axis)
    {
        const double length = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
        if (length < 1.0e-12)
        {
            return Vector3D<>(0.0, 0.0, 1.0);
        }
        return Vector3D<>(axis[0] / length, axis[1] / length, axis[2] / length);
    }

    Vector3D<> unitVector(const Vector3D<>& value)
    {
        const double length = value.norm2();
        if (length < 1.0e-12)
        {
            return Vector3D<>(0.0, 0.0, 1.0);
        }
        return value / length;
    }

    Rotation3D<> rotationAligningZ(const Vector3D<>& axis)
    {
        const Vector3D<> z = unitVector(axis);
        Vector3D<> x;
        if (std::abs(z[2]) < 0.9)
        {
            x = unitVector(cross(Vector3D<>(0.0, 0.0, 1.0), z));
        }
        else
        {
            x = unitVector(cross(Vector3D<>(0.0, 1.0, 0.0), z));
        }
        const Vector3D<> y = cross(z, x);
        return Rotation3D<>(x, y, z);
    }

    Transform3D<> toRwTransform(const RobotTransform3d& transform)
    {
        const auto r = transform.rotation();
        const auto t = transform.translation();
        Rotation3D<> rotation(
            Vector3D<>(r[0], r[3], r[6]),
            Vector3D<>(r[1], r[4], r[7]),
            Vector3D<>(r[2], r[5], r[8]));
        return Transform3D<>(Vector3D<>(t[0], t[1], t[2]), rotation);
    }

    RobotTransform3d fromRwTransform(const Transform3D<>& transform)
    {
        const Rotation3D<>& r = transform.R();
        const Vector3D<>& t = transform.P();
        // RobotTransform3d stores row-major 3x3.
        const std::array<double, 9> rotation = {
            r(0, 0), r(0, 1), r(0, 2),
            r(1, 0), r(1, 1), r(1, 2),
            r(2, 0), r(2, 1), r(2, 2)};
        return RobotTransform3d::fromRt(rotation, {t[0], t[1], t[2]});
    }

    Transform3D<> makeJointDisplacement(
        const RobotRobWorkJointSpec& joint)
    {
        const Transform3D<> origin = toRwTransform(joint.origin);
        const Vector3D<> axis = normalizeAxis(joint.axis);
        const Rotation3D<> align = rotationAligningZ(axis);
        return origin * Transform3D<>(Vector3D<>(0.0, 0.0, 0.0), align);
    }

    Q toQ(const std::vector<double>& values)
    {
        Q q(values.size());
        for (size_t index = 0; index < values.size(); ++index)
        {
            q[index] = values[index];
        }
        return q;
    }

    std::vector<double> fromQ(const Q& q)
    {
        std::vector<double> values(q.size());
        for (size_t index = 0; index < q.size(); ++index)
        {
            values[index] = q[index];
        }
        return values;
    }

    int trajectorySampleCount(double durationSec)
    {
        const int count = static_cast<int>(std::ceil(durationSec / 0.016)) + 1;
        return std::max(2, std::min(count, 5000));
    }
#endif
}

struct RobotRobWorkArmModel::Impl
{
#if defined(ROBOT_HAS_ROBWORK)
    rw::models::WorkCell::Ptr workCell;
    rw::models::SerialDevice::Ptr device;
    rw::kinematics::State state;
    QString name;
#endif
};

RobotRobWorkArmModel::RobotRobWorkArmModel()
    : impl_(std::make_unique<Impl>())
{
}

RobotRobWorkArmModel::~RobotRobWorkArmModel() = default;

bool RobotRobWorkArmModel::isReady() const
{
#if defined(ROBOT_HAS_ROBWORK)
    return impl_ && impl_->workCell && impl_->device;
#else
    return false;
#endif
}

size_t RobotRobWorkArmModel::dof() const
{
#if defined(ROBOT_HAS_ROBWORK)
    return isReady() ? impl_->device->getDOF() : 0;
#else
    return 0;
#endif
}

QString RobotRobWorkArmModel::deviceName() const
{
#if defined(ROBOT_HAS_ROBWORK)
    return impl_ ? impl_->name : QString();
#else
    return QString();
#endif
}

void RobotRobWorkArmModel::clear()
{
#if defined(ROBOT_HAS_ROBWORK)
    if (!impl_)
    {
        return;
    }
    impl_->device = nullptr;
    impl_->workCell = nullptr;
    impl_->name.clear();
#endif
}

bool RobotRobWorkArmModel::buildFromJoints(
    const std::vector<RobotRobWorkJointSpec>& joints,
    const QString& deviceName,
    QString* errorMessage)
{
#if !defined(ROBOT_HAS_ROBWORK)
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK 未链接");
    }
    return false;
#else
    clear();
    if (joints.empty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("关节链为空，无法构建 WorkCell");
        }
        return false;
    }
    if (!robotRobWorkIsAvailable())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 运行时不可用");
        }
        return false;
    }

    try
    {
        const std::string name = deviceName.isEmpty()
            ? std::string("RobotArm")
            : deviceName.toStdString();
        auto workCell = ownedPtr(new rw::models::WorkCell(name));

        auto base = ownedPtr(new rw::kinematics::FixedFrame(
            name + "_Base",
            Transform3D<>::identity()));
        workCell->addFrame(base);

        std::vector<rw::kinematics::Frame*> chain;
        chain.push_back(base.get());
        rw::core::Ptr<rw::kinematics::Frame> parent = base;

        for (size_t index = 0; index < joints.size(); ++index)
        {
            const RobotRobWorkJointSpec& joint = joints[index];
            const std::string jointName = joint.name.isEmpty()
                ? (name + "_J" + std::to_string(index + 1))
                : joint.name.toStdString();
            const Transform3D<> displacement = makeJointDisplacement(joint);

            rw::models::Joint::Ptr rwJoint;
            if (joint.kind == RobotRobWorkJointKind::Prismatic)
            {
                rwJoint = ownedPtr(new rw::models::PrismaticJoint(jointName, displacement));
            }
            else
            {
                rwJoint = ownedPtr(new rw::models::RevoluteJoint(jointName, displacement));
            }

            double minLimit = joint.minLimit;
            double maxLimit = joint.maxLimit;
            if (joint.kind == RobotRobWorkJointKind::Continuous)
            {
                minLimit = -4.0 * 3.141592653589793;
                maxLimit = 4.0 * 3.141592653589793;
            }
            rwJoint->setBounds(Q(1, minLimit), Q(1, maxLimit));
            const double velocity = std::max(1.0e-3, joint.velocityLimit);
            rwJoint->setMaxVelocity(Q(1, velocity));
            rwJoint->setMaxAcceleration(Q(1, velocity * 4.0));

            workCell->addFrame(rwJoint, parent);
            chain.push_back(rwJoint.get());
            parent = rwJoint;
        }

        auto tcp = ownedPtr(new rw::kinematics::FixedFrame(
            name + "_TCP",
            Transform3D<>::identity()));
        workCell->addFrame(tcp, parent);
        chain.push_back(tcp.get());

        rw::kinematics::State state = workCell->getDefaultState();
        auto device = ownedPtr(new rw::models::SerialDevice(chain, name, state));
        workCell->addDevice(device);

        impl_->workCell = workCell;
        impl_->device = device;
        impl_->state = state;
        impl_->name = QString::fromStdString(name);
        return true;
    }
    catch (const std::exception& ex)
    {
        clear();
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("构建 RobWork WorkCell 失败: %1")
                .arg(QString::fromLocal8Bit(ex.what()));
        }
        return false;
    }
#endif
}

std::vector<double> RobotRobWorkArmModel::jointValues() const
{
#if defined(ROBOT_HAS_ROBWORK)
    if (!isReady())
    {
        return {};
    }
    return fromQ(impl_->device->getQ(impl_->state));
#else
    return {};
#endif
}

bool RobotRobWorkArmModel::setJointValues(
    const std::vector<double>& values,
    QString* errorMessage)
{
#if !defined(ROBOT_HAS_ROBWORK)
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK 未链接");
    }
    return false;
#else
    if (!isReady())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 模型未就绪");
        }
        return false;
    }
    if (values.size() != impl_->device->getDOF())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("关节数量不匹配");
        }
        return false;
    }
    try
    {
        impl_->device->setQ(toQ(values), impl_->state);
        return true;
    }
    catch (const std::exception& ex)
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromLocal8Bit(ex.what());
        }
        return false;
    }
#endif
}

RobotRobWorkFkResult RobotRobWorkArmModel::forwardKinematics(
    const std::vector<double>& values) const
{
    RobotRobWorkFkResult result;
#if !defined(ROBOT_HAS_ROBWORK)
    result.message = QStringLiteral("RobWork SDK 未链接");
    return result;
#else
    if (!isReady())
    {
        result.message = QStringLiteral("RobWork 模型未就绪");
        return result;
    }
    if (values.size() != impl_->device->getDOF())
    {
        result.message = QStringLiteral("关节数量不匹配");
        return result;
    }

    try
    {
        rw::kinematics::State state = impl_->state;
        impl_->device->setQ(toQ(values), state);
        result.endEffector = fromRwTransform(impl_->device->baseTend(state));

        const auto joints = impl_->device->getJoints();
        result.linkTransforms.reserve(joints.size());
        rw::kinematics::Frame* base = impl_->device->getBase();
        for (rw::models::Joint* joint : joints)
        {
            const Transform3D<> baseTlink =
                rw::kinematics::Kinematics::frameTframe(base, joint, state);
            result.linkTransforms.push_back(fromRwTransform(baseTlink));
        }
        result.success = true;
        return result;
    }
    catch (const std::exception& ex)
    {
        result.message = QString::fromLocal8Bit(ex.what());
        return result;
    }
#endif
}

bool RobotRobWorkArmModel::inverseKinematics(
    const RobotTransform3d& targetBaseTend,
    const std::vector<double>& seedValues,
    std::vector<double>& outValues,
    QString* errorMessage,
    bool interactive) const
{
#if !defined(ROBOT_HAS_ROBWORK)
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK 未链接");
    }
    return false;
#else
    if (!isReady())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 模型未就绪");
        }
        return false;
    }
    if (seedValues.size() != impl_->device->getDOF())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("种子关节数量不匹配");
        }
        return false;
    }

    try
    {
        rw::kinematics::State state = impl_->state;
        impl_->device->setQ(toQ(seedValues), state);

        rw::invkin::JacobianIKSolver solver(impl_->device, state);
        if (interactive)
        {
            solver.setMaxError(2.0e-3);
            solver.setMaxIterations(20);
        }
        else
        {
            solver.setMaxError(1.0e-5);
            solver.setMaxIterations(80);
        }
        solver.setClampToBounds(true);
        solver.setCheckJointLimits(true);

        const Transform3D<> target = toRwTransform(targetBaseTend);
        const std::vector<Q> solutions = solver.solve(target, state);
        if (solutions.empty())
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("RobWork 逆解无解");
            }
            return false;
        }

        // Prefer the solution closest to the seed.
        size_t bestIndex = 0;
        double bestDistance = std::numeric_limits<double>::max();
        const Q seed = toQ(seedValues);
        for (size_t index = 0; index < solutions.size(); ++index)
        {
            double distance = 0.0;
            for (size_t dof = 0; dof < seed.size() && dof < solutions[index].size(); ++dof)
            {
                const double delta = solutions[index][dof] - seed[dof];
                distance += delta * delta;
            }
            if (distance < bestDistance)
            {
                bestDistance = distance;
                bestIndex = index;
            }
        }
        outValues = fromQ(solutions[bestIndex]);
        return true;
    }
    catch (const std::exception& ex)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 逆解失败: %1")
                .arg(QString::fromLocal8Bit(ex.what()));
        }
        return false;
    }
#endif
}

bool RobotRobWorkArmModel::planP2P(
    const std::vector<double>& qStart,
    const std::vector<double>& qGoal,
    double durationSec,
    RobotRobWorkQTrajectory& outTrajectory,
    QString* errorMessage) const
{
#if !defined(ROBOT_HAS_ROBWORK)
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK 未链接");
    }
    return false;
#else
    if (!isReady())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 模型未就绪");
        }
        return false;
    }
    if (qStart.size() != dof() || qGoal.size() != dof())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("P2P 关节数量不匹配");
        }
        return false;
    }

    try
    {
        const double duration = std::max(0.05, durationSec);
        rw::trajectory::LinearInterpolator<Q> interpolator(toQ(qStart), toQ(qGoal), duration);
        const int sampleCount = trajectorySampleCount(duration);
        outTrajectory = RobotRobWorkQTrajectory{};
        outTrajectory.durationSec = duration;
        outTrajectory.samples.reserve(static_cast<size_t>(sampleCount));
        for (int index = 0; index < sampleCount; ++index)
        {
            const double t = duration * static_cast<double>(index) /
                static_cast<double>(sampleCount - 1);
            RobotRobWorkTimedQ sample;
            sample.timeSec = t;
            sample.q = fromQ(interpolator.x(t));
            outTrajectory.samples.push_back(std::move(sample));
        }
        return true;
    }
    catch (const std::exception& ex)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork P2P 规划失败: %1")
                .arg(QString::fromLocal8Bit(ex.what()));
        }
        return false;
    }
#endif
}

bool RobotRobWorkArmModel::planLinear(
    const RobotTransform3d& startBaseTend,
    const RobotTransform3d& goalBaseTend,
    const std::vector<double>& seedValues,
    double durationSec,
    RobotRobWorkQTrajectory& outTrajectory,
    QString* errorMessage) const
{
#if !defined(ROBOT_HAS_ROBWORK)
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK 未链接");
    }
    return false;
#else
    if (!isReady())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 模型未就绪");
        }
        return false;
    }

    try
    {
        const double duration = std::max(0.05, durationSec);
        rw::trajectory::CartesianLinearInterpolator interpolator(
            toRwTransform(startBaseTend),
            toRwTransform(goalBaseTend),
            duration);

        const int sampleCount = trajectorySampleCount(duration);
        outTrajectory = RobotRobWorkQTrajectory{};
        outTrajectory.durationSec = duration;
        outTrajectory.samples.reserve(static_cast<size_t>(sampleCount));

        std::vector<double> seed = seedValues;
        for (int index = 0; index < sampleCount; ++index)
        {
            const double t = duration * static_cast<double>(index) /
                static_cast<double>(sampleCount - 1);
            const RobotTransform3d target = fromRwTransform(interpolator.x(t));
            std::vector<double> solved;
            QString ikError;
            if (!inverseKinematics(target, seed, solved, &ikError) &&
                !inverseKinematics(target, seed, solved, &ikError, true))
            {
                if (errorMessage)
                {
                    *errorMessage = QStringLiteral("RobWork Linear 逆解失败 (t=%1): %2")
                        .arg(t, 0, 'f', 3)
                        .arg(ikError);
                }
                return false;
            }
            RobotRobWorkTimedQ sample;
            sample.timeSec = t;
            sample.q = solved;
            outTrajectory.samples.push_back(sample);
            seed = std::move(solved);
        }
        return true;
    }
    catch (const std::exception& ex)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork Linear 规划失败: %1")
                .arg(QString::fromLocal8Bit(ex.what()));
        }
        return false;
    }
#endif
}

bool RobotRobWorkArmModel::planLinearTcp(
    const RobotTransform3d& startBaseTcp,
    const RobotTransform3d& goalBaseTcp,
    const RobotTransform3d& flangeToolTransform,
    const std::vector<double>& seedValues,
    double durationSec,
    RobotRobWorkQTrajectory& outTrajectory,
    QString* errorMessage) const
{
#if !defined(ROBOT_HAS_ROBWORK)
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK 未链接");
    }
    return false;
#else
    if (!isReady())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 模型未就绪");
        }
        return false;
    }

    try
    {
        const double duration = std::max(0.05, durationSec);
        const RobotTransform3d toolInverse = flangeToolTransform.inverse();
        const RobotTransform3d exactFlangeGoal = goalBaseTcp.multiply(toolInverse);

        rw::trajectory::CartesianLinearInterpolator interpolator(
            toRwTransform(startBaseTcp),
            toRwTransform(goalBaseTcp),
            duration);

        const int sampleCount = trajectorySampleCount(duration);
        outTrajectory = RobotRobWorkQTrajectory{};
        outTrajectory.durationSec = duration;
        outTrajectory.samples.reserve(static_cast<size_t>(sampleCount));

        std::vector<double> seed = seedValues;
        for (int index = 0; index < sampleCount; ++index)
        {
            const double t = duration * static_cast<double>(index) /
                static_cast<double>(sampleCount - 1);
            const RobotTransform3d tcpTarget = fromRwTransform(interpolator.x(t));
            const RobotTransform3d flangeTarget = tcpTarget.multiply(toolInverse);
            std::vector<double> solved;
            QString ikError;
            if (!inverseKinematics(flangeTarget, seed, solved, &ikError) &&
                !inverseKinematics(flangeTarget, seed, solved, &ikError, true))
            {
                if (errorMessage)
                {
                    *errorMessage = QStringLiteral("RobWork TCP Linear 逆解失败 (t=%1): %2")
                        .arg(t, 0, 'f', 3)
                        .arg(ikError);
                }
                return false;
            }
            RobotRobWorkTimedQ sample;
            sample.timeSec = t;
            sample.q = solved;
            outTrajectory.samples.push_back(std::move(sample));
            seed = std::move(solved);
        }

        std::vector<double> qGoal;
        QString goalIkError;
        if (!inverseKinematics(exactFlangeGoal, seed, qGoal, &goalIkError) &&
            !inverseKinematics(exactFlangeGoal, seed, qGoal, &goalIkError, true))
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("RobWork TCP Linear 终点逆解失败: %1").arg(goalIkError);
            }
            return false;
        }
        if (!outTrajectory.samples.empty())
        {
            outTrajectory.samples.back().q = std::move(qGoal);
        }
        return true;
    }
    catch (const std::exception& ex)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork TCP Linear 规划失败: %1")
                .arg(QString::fromLocal8Bit(ex.what()));
        }
        return false;
    }
#endif
}

bool RobotRobWorkArmModel::planCircularTcp(
    const RobotTransform3d& startBaseTcp,
    const RobotTransform3d& viaBaseTcp,
    const RobotTransform3d& goalBaseTcp,
    const RobotTransform3d& flangeToolTransform,
    const std::vector<double>& seedValues,
    double durationSec,
    RobotRobWorkQTrajectory& outTrajectory,
    QString* errorMessage) const
{
#if !defined(ROBOT_HAS_ROBWORK)
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK 未链接");
    }
    return false;
#else
    if (!isReady())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 模型未就绪");
        }
        return false;
    }

    auto solveTrajectoryIk = [&](const RobotTransform3d& target,
                                 const std::vector<double>& seed,
                                 std::vector<double>& solved,
                                 QString* ikError) -> bool {
        if (inverseKinematics(target, seed, solved, ikError, false))
        {
            return true;
        }
        return inverseKinematics(target, seed, solved, ikError, true);
    };

    const RobotTransform3d toolInverse = flangeToolTransform.inverse();
    const RobotTransform3d exactFlangeGoal = goalBaseTcp.multiply(toolInverse);

    const auto startT = startBaseTcp.translation();
    const auto viaT = viaBaseTcp.translation();
    const auto goalT = goalBaseTcp.translation();
    const Vector3D<> pStart(startT[0], startT[1], startT[2]);
    const Vector3D<> pVia(viaT[0], viaT[1], viaT[2]);
    const Vector3D<> pGoal(goalT[0], goalT[1], goalT[2]);

    if ((pVia - pStart).norm2() < 1.0e-5 || (pGoal - pVia).norm2() < 1.0e-5)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("Circular 中间点不能与起点或终点重合");
        }
        return false;
    }

    auto planArcAsTwoLin = [&]() -> bool {
        const double duration = std::max(0.05, durationSec);
        const double half = duration * 0.5;
        RobotRobWorkQTrajectory first;
        RobotRobWorkQTrajectory second;
        if (!planLinearTcp(
                startBaseTcp,
                viaBaseTcp,
                flangeToolTransform,
                seedValues,
                half,
                first,
                errorMessage))
        {
            return false;
        }
        const std::vector<double>& midSeed =
            first.samples.empty() ? seedValues : first.samples.back().q;
        if (!planLinearTcp(
                viaBaseTcp,
                goalBaseTcp,
                flangeToolTransform,
                midSeed,
                half,
                second,
                errorMessage))
        {
            return false;
        }
        outTrajectory = RobotRobWorkQTrajectory{};
        outTrajectory.durationSec = duration;
        outTrajectory.samples = first.samples;
        for (size_t index = 1; index < second.samples.size(); ++index)
        {
            RobotRobWorkTimedQ sample = second.samples[index];
            sample.timeSec += half;
            outTrajectory.samples.push_back(std::move(sample));
        }
        return true;
    };

    if (cross(pVia - pStart, pGoal - pStart).norm2() < 1.0e-8)
    {
        return planArcAsTwoLin();
    }

    try
    {
        const double duration = std::max(0.05, durationSec);

        const rw::trajectory::CircularInterpolator<Vector3D<>> positionInterpolator(
            pStart, pVia, pGoal, duration);

        const rw::trajectory::LinearInterpolator<Rotation3D<>> rotationInterpolator(
            toRwTransform(startBaseTcp).R(),
            toRwTransform(goalBaseTcp).R(),
            duration);

        const int sampleCount = std::max(3, trajectorySampleCount(duration));
        outTrajectory = RobotRobWorkQTrajectory{};
        outTrajectory.durationSec = duration;
        outTrajectory.samples.reserve(static_cast<size_t>(sampleCount));

        std::vector<double> seed = seedValues;
        for (int index = 0; index < sampleCount; ++index)
        {
            const double t = duration * static_cast<double>(index) /
                static_cast<double>(sampleCount - 1);

            RobotTransform3d tcpTarget;
            if (index + 1 == sampleCount)
            {
                tcpTarget = goalBaseTcp;
            }
            else if (index == 0)
            {
                tcpTarget = startBaseTcp;
            }
            else
            {
                const Vector3D<> position = positionInterpolator.x(t);
                const Rotation3D<> rotation = rotationInterpolator.x(t);
                tcpTarget = fromRwTransform(Transform3D<>(position, rotation));
            }

            const RobotTransform3d flangeTarget = tcpTarget.multiply(toolInverse);
            std::vector<double> solved;
            QString ikError;
            if (!solveTrajectoryIk(flangeTarget, seed, solved, &ikError))
            {
                if (errorMessage)
                {
                    *errorMessage = QStringLiteral("RobWork TCP Circular 逆解失败 (t=%1): %2")
                        .arg(t, 0, 'f', 3)
                        .arg(ikError);
                }
                return false;
            }

            RobotRobWorkTimedQ sample;
            sample.timeSec = t;
            sample.q = solved;
            outTrajectory.samples.push_back(std::move(sample));
            seed = std::move(solved);
        }

        std::vector<double> qGoal;
        QString goalIkError;
        if (!inverseKinematics(exactFlangeGoal, seed, qGoal, &goalIkError) &&
            !inverseKinematics(exactFlangeGoal, seed, qGoal, &goalIkError, true))
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("RobWork TCP Circular 终点逆解失败: %1").arg(goalIkError);
            }
            return false;
        }
        if (!outTrajectory.samples.empty())
        {
            outTrajectory.samples.back().q = std::move(qGoal);
        }
        return true;
    }
    catch (const std::exception& ex)
    {
        const QString what = QString::fromLocal8Bit(ex.what());
        if (what.contains(QStringLiteral("straight line"), Qt::CaseInsensitive))
        {
            return planArcAsTwoLin();
        }
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork TCP Circular 规划失败: %1").arg(what);
        }
        return false;
    }
#endif
}

bool RobotRobWorkArmModel::planCircular(
    const RobotTransform3d& startBaseTend,
    const RobotTransform3d& viaBaseTend,
    const RobotTransform3d& goalBaseTend,
    const std::vector<double>& seedValues,
    double durationSec,
    RobotRobWorkQTrajectory& outTrajectory,
    QString* errorMessage) const
{
#if !defined(ROBOT_HAS_ROBWORK)
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK 未链接");
    }
    return false;
#else
    if (!isReady())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork 模型未就绪");
        }
        return false;
    }

    auto solveTrajectoryIk = [&](const RobotTransform3d& target,
                                 const std::vector<double>& seed,
                                 std::vector<double>& solved,
                                 QString* ikError) -> bool {
        if (inverseKinematics(target, seed, solved, ikError, false))
        {
            return true;
        }
        return inverseKinematics(target, seed, solved, ikError, true);
    };

    const auto startT = startBaseTend.translation();
    const auto viaT = viaBaseTend.translation();
    const auto goalT = goalBaseTend.translation();
    const Vector3D<> pStart(startT[0], startT[1], startT[2]);
    const Vector3D<> pVia(viaT[0], viaT[1], viaT[2]);
    const Vector3D<> pGoal(goalT[0], goalT[1], goalT[2]);

    if ((pVia - pStart).norm2() < 1.0e-5 || (pGoal - pVia).norm2() < 1.0e-5)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("Circular 中间点不能与起点或终点重合");
        }
        return false;
    }

    // 共线时 RobWork CircularInterpolator 会抛异常：退回两段 LIN。
    auto planArcAsTwoLin = [&]() -> bool {
        const double duration = std::max(0.05, durationSec);
        const double half = duration * 0.5;
        RobotRobWorkQTrajectory first;
        RobotRobWorkQTrajectory second;
        if (!planLinear(startBaseTend, viaBaseTend, seedValues, half, first, errorMessage))
        {
            return false;
        }
        const std::vector<double>& midSeed =
            first.samples.empty() ? seedValues : first.samples.back().q;
        if (!planLinear(viaBaseTend, goalBaseTend, midSeed, half, second, errorMessage))
        {
            return false;
        }
        outTrajectory = RobotRobWorkQTrajectory{};
        outTrajectory.durationSec = duration;
        outTrajectory.samples = first.samples;
        for (size_t index = 1; index < second.samples.size(); ++index)
        {
            RobotRobWorkTimedQ sample = second.samples[index];
            sample.timeSec += half;
            outTrajectory.samples.push_back(std::move(sample));
        }
        return true;
    };

    if (cross(pVia - pStart, pGoal - pStart).norm2() < 1.0e-8)
    {
        return planArcAsTwoLin();
    }

    try
    {
        const double duration = std::max(0.05, durationSec);

        // RobWork 三点圆弧：p1=起点, p2=中间点(定方向), p3=终点。
        const rw::trajectory::CircularInterpolator<Vector3D<>> positionInterpolator(
            pStart, pVia, pGoal, duration);

        // 姿态：RobWork Rotation 线性插值（起→终）。
        const rw::trajectory::LinearInterpolator<Rotation3D<>> rotationInterpolator(
            toRwTransform(startBaseTend).R(),
            toRwTransform(goalBaseTend).R(),
            duration);

        const int sampleCount = std::max(3, trajectorySampleCount(duration));
        outTrajectory = RobotRobWorkQTrajectory{};
        outTrajectory.durationSec = duration;
        outTrajectory.samples.reserve(static_cast<size_t>(sampleCount));

        // 整段轨迹每个采样点都做 IK（以上一点解为种子，保证构型连续）。
        std::vector<double> seed = seedValues;
        for (int index = 0; index < sampleCount; ++index)
        {
            const double t = duration * static_cast<double>(index) /
                static_cast<double>(sampleCount - 1);

            RobotTransform3d target;
            if (index + 1 == sampleCount)
            {
                target = goalBaseTend;
            }
            else if (index == 0)
            {
                target = startBaseTend;
            }
            else
            {
                const Vector3D<> position = positionInterpolator.x(t);
                const Rotation3D<> rotation = rotationInterpolator.x(t);
                target = fromRwTransform(Transform3D<>(position, rotation));
            }

            std::vector<double> solved;
            QString ikError;
            if (!solveTrajectoryIk(target, seed, solved, &ikError))
            {
                if (errorMessage)
                {
                    *errorMessage = QStringLiteral("RobWork Circular 逆解失败 (t=%1): %2")
                        .arg(t, 0, 'f', 3)
                        .arg(ikError);
                }
                return false;
            }

            RobotRobWorkTimedQ sample;
            sample.timeSec = t;
            sample.q = solved;
            outTrajectory.samples.push_back(std::move(sample));
            seed = std::move(solved);
        }
        return true;
    }
    catch (const std::exception& ex)
    {
        const QString what = QString::fromLocal8Bit(ex.what());
        // 仅共线时退回两段直线；其它异常直接失败。
        if (what.contains(QStringLiteral("straight line"), Qt::CaseInsensitive))
        {
            return planArcAsTwoLin();
        }
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("RobWork Circular 规划失败: %1").arg(what);
        }
        return false;
    }
#endif
}
