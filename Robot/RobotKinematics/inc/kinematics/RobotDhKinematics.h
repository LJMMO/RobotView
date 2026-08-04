#ifndef _ROBOTKINEMATICS_DH_KINEMATICS_H_
#define _ROBOTKINEMATICS_DH_KINEMATICS_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "kinematics/RobotDhJoint.h"

#include <vector>

struct ROBOTKINEMATICS_API RobotKinematicsResult
{
    bool success = false;
    QString message;
    RobotTransform3d endEffector;
    std::vector<RobotTransform3d> linkTransforms;
};

class ROBOTKINEMATICS_API RobotDhKinematics
{
public:
    static RobotTransform3d dhTransform(
        const RobotDhJoint& joint,
        double jointValue);

    static RobotKinematicsResult forwardKinematics(
        const std::vector<RobotDhJoint>& joints,
        const std::vector<double>& jointValues);

    static bool inverseKinematics(
        const std::vector<RobotDhJoint>& joints,
        const std::vector<double>& seedJointValues,
        const RobotTransform3d& targetPose,
        std::vector<double>& outJointValues,
        QString* errorMessage = nullptr,
        int maxIterations = 200,
        double positionToleranceMeters = 1e-4,
        double orientationToleranceRad = 1e-3);
};

#endif // _ROBOTKINEMATICS_DH_KINEMATICS_H_
