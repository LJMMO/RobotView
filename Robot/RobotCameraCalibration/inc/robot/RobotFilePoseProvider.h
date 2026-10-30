#ifndef _ROBOTCAMERACALIBRATION_FILE_ROBOT_POSE_PROVIDER_H_
#define _ROBOTCAMERACALIBRATION_FILE_ROBOT_POSE_PROVIDER_H_
#include "RobotExport.h"

#include "robot/RobotPoseProvider.h"

#include <QString>

class ROBOTCAMERACALIBRATION_API RobotFilePoseProvider : public RobotPoseProvider
{
public:
    explicit RobotFilePoseProvider(QString filePath);

    void setFilePath(const QString& filePath);
    QString filePath() const;

    QString name() const override;
    bool isConnected() const override;
    bool readPose(Pose6d& pose, QString& message) override;

private:
    QString filePath_;
};

#endif // _ROBOTCAMERACALIBRATION_FILE_ROBOT_POSE_PROVIDER_H_
