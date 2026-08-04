#include "simulation/RobotCartesianPathSampler.h"

#include "core/RobotTransform3d.h"

#include <algorithm>
#include <cmath>

namespace
{
    Pose6d poseFromTransform(const RobotTransform3d& transform)
    {
        return transform.toPose();
    }

    RobotTransform3d slerpTransform(const RobotTransform3d& start, const RobotTransform3d& end, double t)
    {
        const auto startTranslation = start.translation();
        const auto endTranslation = end.translation();
        const std::array<double, 3> translation = {
            startTranslation[0] + (endTranslation[0] - startTranslation[0]) * t,
            startTranslation[1] + (endTranslation[1] - startTranslation[1]) * t,
            startTranslation[2] + (endTranslation[2] - startTranslation[2]) * t,
        };

        const auto startRotation = start.rotation();
        const auto endRotation = end.rotation();
        const auto relative = MathUtils::rotationMultiply(
            MathUtils::rotationTranspose(startRotation),
            endRotation);
        std::array<double, 3> axisAngle{};
        MathUtils::rodriguesToAxisAngle(relative, axisAngle);
        axisAngle[0] *= t;
        axisAngle[1] *= t;
        axisAngle[2] *= t;
        const auto interpolatedRotation = MathUtils::rotationMultiply(
            startRotation,
            MathUtils::rodrigues(axisAngle));
        return RobotTransform3d::fromRt(interpolatedRotation, translation);
    }

    struct Vec3
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;

        Vec3() = default;
        Vec3(double xIn, double yIn, double zIn) : x(xIn), y(yIn), z(zIn) {}
        explicit Vec3(const std::array<double, 3>& v) : x(v[0]), y(v[1]), z(v[2]) {}

        Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
        Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
        Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    };

    double dot(const Vec3& a, const Vec3& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    Vec3 cross(const Vec3& a, const Vec3& b)
    {
        return {
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
    }

    double norm(const Vec3& v)
    {
        return std::sqrt(dot(v, v));
    }

    Vec3 normalize(const Vec3& v)
    {
        const double length = norm(v);
        if (length < 1.0e-12)
        {
            return {0.0, 0.0, 1.0};
        }
        return v * (1.0 / length);
    }

}

double RobotCartesianPathSampler::smoothStep01(double t)
{
    t = std::max(0.0, std::min(1.0, t));
    return t * t * (3.0 - 2.0 * t);
}

Pose6d RobotCartesianPathSampler::interpolateLinear(const Pose6d& start, const Pose6d& end, double t)
{
    const double u = smoothStep01(t);
    const RobotTransform3d startTransform = RobotTransform3d::fromPose(start);
    const RobotTransform3d endTransform = RobotTransform3d::fromPose(end);
    return poseFromTransform(slerpTransform(startTransform, endTransform, u));
}

Pose6d RobotCartesianPathSampler::interpolateArc(
    const Pose6d& start,
    const Pose6d& via,
    const Pose6d& end,
    double t)
{
    const double u = std::max(0.0, std::min(1.0, t));
    const RobotTransform3d startTransform = RobotTransform3d::fromPose(start);
    const RobotTransform3d viaTransform = RobotTransform3d::fromPose(via);
    const RobotTransform3d endTransform = RobotTransform3d::fromPose(end);

    const Vec3 p0(startTransform.translation());
    const Vec3 p1(viaTransform.translation());
    const Vec3 p2(endTransform.translation());
    const Vec3 a = p1 - p0;
    const Vec3 b = p2 - p0;
    const Vec3 normal = cross(a, b);
    const double normalNorm2 = dot(normal, normal);
    if (normalNorm2 < 1.0e-16)
    {
        if (u <= 0.5)
        {
            return interpolateLinear(start, via, u * 2.0);
        }
        return interpolateLinear(via, end, (u - 0.5) * 2.0);
    }

    const double aNorm2 = dot(a, a);
    const double bNorm2 = dot(b, b);
    const Vec3 center =
        p0 + (cross(a, normal) * bNorm2 + cross(normal, b) * aNorm2) * (1.0 / (2.0 * normalNorm2));
    const Vec3 basisU = normalize(p0 - center);
    const Vec3 planeN = normalize(normal);
    const Vec3 basisV = normalize(cross(planeN, basisU));
    const double radius = norm(p0 - center);
    if (radius < 1.0e-9)
    {
        return interpolateLinear(start, end, u);
    }

    auto angleOf = [&](const Vec3& point) {
        const Vec3 r = point - center;
        return std::atan2(dot(r, basisV), dot(r, basisU));
    };
    auto to2Pi = [](double angle) {
        constexpr double twoPi = 2.0 * MathUtils::kPi;
        double value = std::fmod(angle, twoPi);
        if (value < 0.0)
        {
            value += twoPi;
        }
        return value;
    };

    // 与 planCircular 一致：取包含中间点的那段三点圆弧。
    const double aVia = to2Pi(angleOf(p1));
    const double aGoal = to2Pi(angleOf(p2));
    const double sweep = (aVia > 1.0e-9 && aVia < aGoal - 1.0e-9)
        ? aGoal
        : (aGoal - 2.0 * MathUtils::kPi);

    const double theta = sweep * u;
    const Vec3 position = center + (basisU * std::cos(theta) + basisV * std::sin(theta)) * radius;

    const auto startR = startTransform.rotation();
    const auto endR = endTransform.rotation();
    const auto relative = MathUtils::rotationMultiply(
        MathUtils::rotationTranspose(startR),
        endR);
    std::array<double, 3> axisAngle{};
    MathUtils::rodriguesToAxisAngle(relative, axisAngle);
    axisAngle[0] *= u;
    axisAngle[1] *= u;
    axisAngle[2] *= u;
    const auto rotation = MathUtils::rotationMultiply(startR, MathUtils::rodrigues(axisAngle));
    return poseFromTransform(RobotTransform3d::fromRt(rotation, {position.x, position.y, position.z}));
}

Pose6d RobotCartesianPathSampler::sampleInstruction(
    const RobotMotionInstruction& instruction,
    const Pose6d& startPose,
    double t)
{
    if (robotInstructionIsLogic(instruction.type))
    {
        return startPose;
    }

    switch (instruction.type)
    {
    case RobotMotionInstructionType::Linear:
        return interpolateLinear(startPose, instruction.target, t);
    case RobotMotionInstructionType::Circular:
        return interpolateArc(startPose, instruction.via, instruction.target, t);
    case RobotMotionInstructionType::P2P:
    default:
        // P2P：关节空间语义，此处用末端直线插值近似预览
        return interpolateLinear(startPose, instruction.target, t);
    }
}
