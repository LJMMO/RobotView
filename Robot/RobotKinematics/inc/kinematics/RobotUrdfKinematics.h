#ifndef _ROBOTKINEMATICS_URDF_KINEMATICS_H_
#define _ROBOTKINEMATICS_URDF_KINEMATICS_H_
#include "RobotExport.h"

#include "kinematics/RobotDhKinematics.h"
#include "kinematics/RobotUrdfJoint.h"

#include <vector>

class ROBOTKINEMATICS_API RobotUrdfKinematics
{
public:
    static RobotTransform3d jointMotionTransform(const RobotUrdfJoint& joint, double jointValue);
    static RobotTransform3d jointTotalTransform(const RobotUrdfJoint& joint, double jointValue);

    static RobotKinematicsResult forwardKinematics(
        const std::vector<RobotUrdfJoint>& joints,
        const std::vector<double>& jointValues);

    static bool inverseKinematics(
        const std::vector<RobotUrdfJoint>& joints,
        const std::vector<double>& seedJointValues,
        const RobotTransform3d& targetPose,
        std::vector<double>& outJointValues,
        QString* errorMessage = nullptr,
        int maxIterations = 80,
        double positionToleranceMeters = 1.0e-4,
        double orientationToleranceRad = 1.0e-3);
};

#endif // _ROBOTKINEMATICS_URDF_KINEMATICS_H_
