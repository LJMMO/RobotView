#include "kinematics/RobotSixAxisAnalyticalIk.h"

#include "kinematics/RobotDhKinematics.h"

#include <cmath>
#include <limits>

namespace
{
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kEps = 1e-9;

    std::array<double, 3> rotationColumn(const std::array<double, 9>& rotation, int columnIndex)
    {
        return {
            rotation[static_cast<size_t>(columnIndex * 3)],
            rotation[static_cast<size_t>(columnIndex * 3 + 1)],
            rotation[static_cast<size_t>(columnIndex * 3 + 2)]};
    }

    double normalizeAngle(double angle)
    {
        while (angle > kPi)
        {
            angle -= 2.0 * kPi;
        }
        while (angle < -kPi)
        {
            angle += 2.0 * kPi;
        }
        return angle;
    }

    double pickClosestAngle(double candidate, double reference)
    {
        const double delta = normalizeAngle(candidate - reference);
        return reference + delta;
    }

    void clampJointValues(
        const std::vector<RobotDhJoint>& joints,
        std::vector<double>& values)
    {
        for (size_t index = 0; index < joints.size() && index < values.size(); ++index)
        {
            values[index] = std::max(
                joints[index].minLimit,
                std::min(joints[index].maxLimit, values[index]));
        }
    }

    bool solveWrist(
        const std::vector<RobotDhJoint>& joints,
        const RobotTransform3d& targetPose,
        const std::vector<double>& seed,
        double theta1,
        double theta2,
        double theta3,
        std::vector<double>& solution)
    {
        std::vector<double> armAngles = {theta1, theta2, theta3, 0.0, 0.0, 0.0};
        const RobotKinematicsResult fk3 = RobotDhKinematics::forwardKinematics(
            {joints.begin(), joints.begin() + 3},
            {armAngles.begin(), armAngles.begin() + 3});
        if (!fk3.success || fk3.linkTransforms.size() < 3)
        {
            return false;
        }

        const RobotTransform3d t03 = fk3.linkTransforms[2];
        const RobotTransform3d t36 = t03.inverse().multiply(targetPose);

        const auto rotation = t36.rotation();
        const double r13 = rotation[2];
        const double r23 = rotation[5];
        const double r33 = rotation[8];
        const double r32 = rotation[7];
        const double r31 = rotation[6];

        double theta5 = std::acos(std::max(-1.0, std::min(1.0, r33)));
        double theta4 = 0.0;
        double theta6 = 0.0;

        if (std::abs(std::sin(theta5)) > 1e-4)
        {
            theta4 = std::atan2(r23, r13);
            theta6 = std::atan2(r32, -r31);
        }
        else
        {
            theta5 = seed.size() > 4 ? seed[4] : 0.0;
            const double r11 = rotation[0];
            const double r12 = rotation[1];
            theta4 = std::atan2(-r12, r11);
            theta6 = 0.0;
        }

        solution = {
            pickClosestAngle(theta1 - joints[0].thetaOffset, seed[0]),
            pickClosestAngle(theta2 - joints[1].thetaOffset, seed[1]),
            pickClosestAngle(theta3 - joints[2].thetaOffset, seed[2]),
            pickClosestAngle(theta4 - joints[3].thetaOffset, seed[3]),
            pickClosestAngle(theta5 - joints[4].thetaOffset, seed[4]),
            pickClosestAngle(theta6 - joints[5].thetaOffset, seed[5])};
        clampJointValues(joints, solution);
        return true;
    }
}

bool RobotSixAxisAnalyticalIk::isSupported(const std::vector<RobotDhJoint>& joints)
{
    if (joints.size() != 6)
    {
        return false;
    }
    for (const RobotDhJoint& joint : joints)
    {
        if (joint.type != RobotJointType::Revolute)
        {
            return false;
        }
    }
    return true;
}

bool RobotSixAxisAnalyticalIk::solve(
    const std::vector<RobotDhJoint>& joints,
    const std::vector<double>& seedJointValues,
    const RobotTransform3d& targetPose,
    std::vector<double>& outJointValues,
    QString* errorMessage)
{
    if (!isSupported(joints))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("解析逆解仅支持 6 轴旋转关节机械臂");
        }
        return false;
    }

    std::vector<double> seed = seedJointValues;
    if (seed.size() != 6)
    {
        seed.assign(6, 0.0);
    }

    const auto targetTranslation = targetPose.translation();
    const auto targetRotation = targetPose.rotation();
    const auto approach = rotationColumn(targetRotation, 2);

    const double d6 = joints[5].d;
    const double wx = targetTranslation[0] - d6 * approach[0];
    const double wy = targetTranslation[1] - d6 * approach[1];
    const double wz = targetTranslation[2] - d6 * approach[2];

    const double a1 = joints[0].a;
    const double a2 = joints[1].a;
    const double a3 = joints[2].a;
    const double d1 = joints[0].d;
    const double d4 = joints[3].d;

    const double r = std::sqrt(wx * wx + wy * wy) - a1;
    const double s = wz - d1;
    const double dist23 = std::sqrt(r * r + s * s);
    const double maxReach = std::abs(a2) + std::abs(a3);
    if (dist23 > maxReach + 1e-4)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("目标超出工作空间（腕心距离 %1 > 可达 %2）")
                .arg(dist23, 0, 'f', 4)
                .arg(maxReach, 0, 'f', 4);
        }
        return false;
    }

    const double cos3 = (a2 * a2 + a3 * a3 - dist23 * dist23) / (2.0 * std::abs(a2 * a3) + kEps);
    if (cos3 < -1.0 - 1e-4 || cos3 > 1.0 + 1e-4)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("目标接近臂奇异位形，解析逆解无解");
        }
        return false;
    }

    const double theta1Candidates[] = {
        std::atan2(wy, wx),
        std::atan2(wy, wx) + kPi};

    const double clampedCos3 = std::max(-1.0, std::min(1.0, cos3));
    const double theta3Offsets[] = {std::acos(clampedCos3), -std::acos(clampedCos3)};

    std::vector<double> bestSolution;
    double bestCost = std::numeric_limits<double>::max();

    for (double theta1Raw : theta1Candidates)
    {
        for (double theta3Offset : theta3Offsets)
        {
            const double alpha = std::atan2(s, r);
            const double beta = std::atan2(
                std::abs(a3) * std::sin(theta3Offset),
                std::abs(a2) + std::abs(a3) * std::cos(theta3Offset));
            const double theta2Raw = alpha - beta;
            const double theta3Raw = theta3Offset;

            std::vector<double> candidate;
            if (!solveWrist(joints, targetPose, seed, theta1Raw, theta2Raw, theta3Raw, candidate))
            {
                continue;
            }

            const RobotKinematicsResult verify = RobotDhKinematics::forwardKinematics(joints, candidate);
            if (!verify.success)
            {
                continue;
            }

            double cost = 0.0;
            for (size_t index = 0; index < 6; ++index)
            {
                const double delta = normalizeAngle(candidate[index] - seed[index]);
                cost += delta * delta;
            }

            const auto errT = verify.endEffector.translation();
            cost += 10.0 * (
                (errT[0] - targetTranslation[0]) * (errT[0] - targetTranslation[0]) +
                (errT[1] - targetTranslation[1]) * (errT[1] - targetTranslation[1]) +
                (errT[2] - targetTranslation[2]) * (errT[2] - targetTranslation[2]));

            if (cost < bestCost)
            {
                bestCost = cost;
                bestSolution = candidate;
            }
        }
    }

    if (bestSolution.empty())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("6 轴解析逆解未找到有效解");
        }
        return false;
    }

    outJointValues = bestSolution;
    return true;
}
