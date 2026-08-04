#ifndef _ROBOTKINEMATICS_CARTESIAN_PATH_SAMPLER_H_
#define _ROBOTKINEMATICS_CARTESIAN_PATH_SAMPLER_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "simulation/RobotMotionInstruction.h"

namespace RobotCartesianPathSampler
{
    double smoothStep01(double t);

    Pose6d interpolateLinear(const Pose6d& start, const Pose6d& end, double t);
    Pose6d interpolateArc(const Pose6d& start, const Pose6d& via, const Pose6d& end, double t);
    Pose6d sampleInstruction(
        const RobotMotionInstruction& instruction,
        const Pose6d& startPose,
        double t);
}

#endif // _ROBOTKINEMATICS_CARTESIAN_PATH_SAMPLER_H_
