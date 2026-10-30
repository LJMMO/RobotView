#ifndef _ROBOTKINEMATICS_SIX_AXIS_ANALYTICAL_IK_H_
#define _ROBOTKINEMATICS_SIX_AXIS_ANALYTICAL_IK_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "kinematics/RobotDhJoint.h"

#include <QString>
#include <vector>

class ROBOTKINEMATICS_API RobotSixAxisAnalyticalIk
{
public:
    static bool isSupported(const std::vector<RobotDhJoint>& joints);

    static bool solve(
        const std::vector<RobotDhJoint>& joints,
        const std::vector<double>& seedJointValues,
        const RobotTransform3d& targetPose,
        std::vector<double>& outJointValues,
        QString* errorMessage = nullptr);
};

#endif // _ROBOTKINEMATICS_SIX_AXIS_ANALYTICAL_IK_H_
