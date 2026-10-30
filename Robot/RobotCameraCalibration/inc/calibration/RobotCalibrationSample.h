#ifndef _ROBOTCAMERACALIBRATION_CALIBRATION_SAMPLE_H_
#define _ROBOTCAMERACALIBRATION_CALIBRATION_SAMPLE_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "vision/RobotCameraModel.h"

#include <QString>
#include <vector>

struct ROBOTCAMERACALIBRATION_API RobotCalibrationSample
{
    int id = 0;
    CalibrationType type = CalibrationType::EyeInHand;
    QString imagePath;
    Pose6d robotPose;
    std::vector<Point2d> corners;
    Point3d markerInCamera;
    RobotTransform3d boardInCamera;
    double reprojectionError = 0.0;
    bool cornersValid = false;
    bool poseValid = false;
    QString status;
};

#endif // _ROBOTCAMERACALIBRATION_CALIBRATION_SAMPLE_H_
