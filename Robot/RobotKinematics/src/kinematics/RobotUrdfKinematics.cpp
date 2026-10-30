#include "kinematics/RobotUrdfKinematics.h"



#include <QString>



#include <cmath>



namespace

{

    std::array<double, 3> normalizeAxis(const std::array<double, 3>& axis)

    {

        const double length = std::sqrt(

            axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);

        if (length < 1.0e-12)

        {

            return {0.0, 0.0, 1.0};

        }

        return {axis[0] / length, axis[1] / length, axis[2] / length};

    }



    std::array<double, 6> poseError6(

        const RobotTransform3d& current,

        const RobotTransform3d& target)

    {

        const auto currentTranslation = current.translation();

        const auto targetTranslation = target.translation();

        const auto currentRotation = current.rotation();

        const auto targetRotation = target.rotation();

        const auto relative = MathUtils::rotationMultiply(

            MathUtils::rotationTranspose(currentRotation),

            targetRotation);



        std::array<double, 3> axisAngle{};

        MathUtils::rodriguesToAxisAngle(relative, axisAngle);

        return {

            targetTranslation[0] - currentTranslation[0],

            targetTranslation[1] - currentTranslation[1],

            targetTranslation[2] - currentTranslation[2],

            axisAngle[0],

            axisAngle[1],

            axisAngle[2]};

    }



    void clampJointValues(

        const std::vector<RobotUrdfJoint>& joints,

        std::vector<double>& values)

    {

        for (size_t index = 0; index < joints.size() && index < values.size(); ++index)

        {

            if (joints[index].type == RobotUrdfJointType::Continuous)

            {

                continue;

            }

            values[index] = std::max(

                joints[index].minLimit,

                std::min(joints[index].maxLimit, values[index]));

        }

    }

}



RobotTransform3d RobotUrdfKinematics::jointMotionTransform(

    const RobotUrdfJoint& joint,

    double jointValue)

{

    switch (joint.type)

    {

    case RobotUrdfJointType::Fixed:

        return RobotTransform3d::identity();

    case RobotUrdfJointType::Prismatic:

    {

        const auto axis = normalizeAxis(joint.axis);

        return RobotTransform3d::fromRt(

            {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0},

            {axis[0] * jointValue, axis[1] * jointValue, axis[2] * jointValue});

    }

    case RobotUrdfJointType::Revolute:

    case RobotUrdfJointType::Continuous:

    default:

    {

        const auto axis = normalizeAxis(joint.axis);

        const std::array<double, 3> axisAngle = {

            axis[0] * jointValue,

            axis[1] * jointValue,

            axis[2] * jointValue};

        return RobotTransform3d::fromRt(MathUtils::rodrigues(axisAngle), {0.0, 0.0, 0.0});

    }

    }

}



RobotTransform3d RobotUrdfKinematics::jointTotalTransform(

    const RobotUrdfJoint& joint,

    double jointValue)

{

    return joint.origin.multiply(jointMotionTransform(joint, jointValue));

}



RobotKinematicsResult RobotUrdfKinematics::forwardKinematics(

    const std::vector<RobotUrdfJoint>& joints,

    const std::vector<double>& jointValues)

{

    RobotKinematicsResult result;

    if (joints.empty())

    {

        result.message = QStringLiteral("URDF 关节列表为空");

        return result;

    }

    if (jointValues.size() != joints.size())

    {

        result.message = QStringLiteral("关节角数量与 URDF 关节数不一致");

        return result;

    }



    RobotTransform3d cumulative = RobotTransform3d::identity();

    result.linkTransforms.reserve(joints.size());

    for (size_t index = 0; index < joints.size(); ++index)

    {

        cumulative = cumulative.multiply(jointTotalTransform(joints[index], jointValues[index]));

        result.linkTransforms.push_back(cumulative);

    }



    result.endEffector = cumulative;

    result.success = true;

    return result;

}



bool RobotUrdfKinematics::inverseKinematics(

    const std::vector<RobotUrdfJoint>& joints,

    const std::vector<double>& seedJointValues,

    const RobotTransform3d& targetPose,

    std::vector<double>& outJointValues,

    QString* errorMessage,

    int maxIterations,

    double positionToleranceMm,

    double orientationToleranceRad)

{

    if (joints.empty())

    {

        if (errorMessage)

        {

            *errorMessage = QStringLiteral("URDF 关节列表为空");

        }

        return false;

    }



    outJointValues = seedJointValues;

    if (outJointValues.size() != joints.size())

    {

        outJointValues.assign(joints.size(), 0.0);

    }

    clampJointValues(joints, outJointValues);



    constexpr double damping = 80.0;

    constexpr double delta = 1e-4;



    for (int iteration = 0; iteration < maxIterations; ++iteration)

    {

        const RobotKinematicsResult currentFk = forwardKinematics(joints, outJointValues);

        if (!currentFk.success)

        {

            if (errorMessage)

            {

                *errorMessage = currentFk.message;

            }

            return false;

        }



        const std::array<double, 6> combinedError = poseError6(currentFk.endEffector, targetPose);



        const double positionNorm = std::sqrt(

            combinedError[0] * combinedError[0] +

            combinedError[1] * combinedError[1] +

            combinedError[2] * combinedError[2]);

        const double orientationNorm = std::sqrt(

            combinedError[3] * combinedError[3] +

            combinedError[4] * combinedError[4] +

            combinedError[5] * combinedError[5]);

        if (positionNorm <= positionToleranceMm &&

            orientationNorm <= orientationToleranceRad)

        {

            return true;

        }



        const size_t dof = joints.size();

        std::vector<std::vector<double>> jacobian(6, std::vector<double>(dof, 0.0));

        for (size_t jointIndex = 0; jointIndex < dof; ++jointIndex)

        {

            std::vector<double> perturbed = outJointValues;

            perturbed[jointIndex] += delta;

            clampJointValues(joints, perturbed);

            const RobotKinematicsResult perturbedFk = forwardKinematics(joints, perturbed);

            if (!perturbedFk.success)

            {

                continue;

            }

            const auto deltaError = poseError6(perturbedFk.endEffector, currentFk.endEffector);

            jacobian[0][jointIndex] = deltaError[0] / delta;

            jacobian[1][jointIndex] = deltaError[1] / delta;

            jacobian[2][jointIndex] = deltaError[2] / delta;

            jacobian[3][jointIndex] = deltaError[3] / delta;

            jacobian[4][jointIndex] = deltaError[4] / delta;

            jacobian[5][jointIndex] = deltaError[5] / delta;

        }



        std::vector<std::vector<double>> jjt(6, std::vector<double>(6, 0.0));

        for (int row = 0; row < 6; ++row)

        {

            for (int col = 0; col < 6; ++col)

            {

                double sum = 0.0;

                for (size_t jointIndex = 0; jointIndex < dof; ++jointIndex)

                {

                    sum += jacobian[static_cast<size_t>(row)][jointIndex] *

                           jacobian[static_cast<size_t>(col)][jointIndex];

                }

                jjt[static_cast<size_t>(row)][static_cast<size_t>(col)] = sum;

            }

            jjt[static_cast<size_t>(row)][static_cast<size_t>(row)] += damping * damping;

        }



        const std::vector<double> rhs = {

            combinedError[0], combinedError[1], combinedError[2],

            combinedError[3], combinedError[4], combinedError[5]};

        std::vector<double> lambda;

        if (!MathUtils::solveLinearSystem(jjt, rhs, lambda))

        {

            if (errorMessage)

            {

                *errorMessage = QStringLiteral("逆解线性方程求解失败");

            }

            return false;

        }



        for (size_t jointIndex = 0; jointIndex < dof; ++jointIndex)

        {

            for (int row = 0; row < 6; ++row)

            {

                outJointValues[jointIndex] +=

                    jacobian[static_cast<size_t>(row)][jointIndex] *

                    lambda[static_cast<size_t>(row)];

            }

        }

        clampJointValues(joints, outJointValues);

    }



    if (errorMessage)

    {

        *errorMessage = QStringLiteral("逆解未在迭代次数内收敛");

    }

    return false;

}

