#ifndef ROBOT_ROBWORK_JOINT_SPEC_H_
#define ROBOT_ROBWORK_JOINT_SPEC_H_

#include "core/RobotTransform3d.h"

#include <QString>
#include <array>
#include <vector>

/// Neutral joint-chain description for building a RobWork SerialDevice.
/// Units: millimeters / radians. Revolute limits stay radians; prismatic limits are millimeters.
enum class RobotRobWorkJointKind
{
    Revolute = 0,
    Continuous,
    Prismatic
};

struct RobotRobWorkJointSpec
{
    QString name;
    RobotRobWorkJointKind kind = RobotRobWorkJointKind::Revolute;
    RobotTransform3d origin = RobotTransform3d::identity();
    std::array<double, 3> axis = {0.0, 0.0, 1.0};
    double minLimit = -3.141592653589793;
    double maxLimit = 3.141592653589793;
    double velocityLimit = 1.0;
};

struct RobotRobWorkFkResult
{
    bool success = false;
    QString message;
    RobotTransform3d endEffector = RobotTransform3d::identity();
    std::vector<RobotTransform3d> linkTransforms;
};

struct RobotRobWorkTimedQ
{
    double timeSec = 0.0;
    std::vector<double> q;
};

struct RobotRobWorkQTrajectory
{
    double durationSec = 0.0;
    std::vector<RobotRobWorkTimedQ> samples;

    bool empty() const { return samples.empty(); }

    bool sampleAt(double timeSec, std::vector<double>& outQ) const
    {
        if (samples.empty())
        {
            return false;
        }
        if (timeSec <= samples.front().timeSec)
        {
            outQ = samples.front().q;
            return true;
        }
        if (timeSec >= samples.back().timeSec)
        {
            outQ = samples.back().q;
            return true;
        }
        for (size_t index = 1; index < samples.size(); ++index)
        {
            const auto& prev = samples[index - 1];
            const auto& next = samples[index];
            if (timeSec > next.timeSec)
            {
                continue;
            }
            const double span = next.timeSec - prev.timeSec;
            const double alpha = span > 1.0e-12 ? (timeSec - prev.timeSec) / span : 1.0;
            outQ.resize(prev.q.size());
            for (size_t dof = 0; dof < prev.q.size() && dof < next.q.size(); ++dof)
            {
                outQ[dof] = prev.q[dof] + (next.q[dof] - prev.q[dof]) * alpha;
            }
            return true;
        }
        outQ = samples.back().q;
        return true;
    }
};

#endif // ROBOT_ROBWORK_JOINT_SPEC_H_
