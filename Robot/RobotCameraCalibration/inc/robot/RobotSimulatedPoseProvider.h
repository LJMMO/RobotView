#ifndef _ROBOTCAMERACALIBRATION_SIMULATED_ROBOT_POSE_PROVIDER_H_
#define _ROBOTCAMERACALIBRATION_SIMULATED_ROBOT_POSE_PROVIDER_H_
#include "RobotExport.h"

#include "robot/RobotPoseProvider.h"

class ROBOTCAMERACALIBRATION_API RobotSimulatedPoseProvider : public RobotPoseProvider
{
public:
    QString name() const override;
    bool isConnected() const override;
    bool readPose(Pose6d& pose, QString& message) override;

private:
    int index_ = 0;
};

#endif // _ROBOTCAMERACALIBRATION_SIMULATED_ROBOT_POSE_PROVIDER_H_
