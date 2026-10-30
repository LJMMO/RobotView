#ifndef _ROBOTKINEMATICS_PROGRAM_TRAJECTORY_H_
#define _ROBOTKINEMATICS_PROGRAM_TRAJECTORY_H_

#include <vector>

struct RobotProgramTimedQ
{
    double timeSec = 0.0;
    std::vector<double> q;
};

struct RobotProgramTrajectory
{
    double durationSec = 0.0;
    std::vector<RobotProgramTimedQ> samples;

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

#endif // _ROBOTKINEMATICS_PROGRAM_TRAJECTORY_H_
