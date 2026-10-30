#ifndef _ROBOTCAMERACALIBRATION_I_ROBOT_POSE_PROVIDER_H_
#define _ROBOTCAMERACALIBRATION_I_ROBOT_POSE_PROVIDER_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"

#include <QString>

class ROBOTCAMERACALIBRATION_API RobotPoseProvider
{
public:
    virtual ~RobotPoseProvider() = default;
    virtual QString name() const = 0;
    virtual bool isConnected() const = 0;
    virtual bool readPose(Pose6d& pose, QString& message) = 0;
};

#endif // _ROBOTCAMERACALIBRATION_I_ROBOT_POSE_PROVIDER_H_
