#ifndef _ROBOTCAMERACALIBRATION_HAND_EYE_ENGINE_H_
#define _ROBOTCAMERACALIBRATION_HAND_EYE_ENGINE_H_
#include "RobotExport.h"

#include "calibration/RobotCalibrationSample.h"
#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "vision/RobotCameraModel.h"

#include <QImage>
#include <QString>
#include <QStringList>
#include <vector>

class ROBOTCAMERACALIBRATION_API RobotHandEyeEngine
{
public:
    struct DetectResult
    {
        bool success = false;
        std::vector<Point2d> corners;
        QImage annotatedImage;
        QString message;
    };

    struct CalibrateResult
    {
        bool success = false;
        RobotTransform3d transform;
        double meanSampleErrorMm = 0.0;
        double maxSampleErrorMm = 0.0;
        double translationErrorMm = 0.0;
        double rotationErrorDeg = 0.0;
        std::vector<double> sampleErrors;
        QString message;
        QStringList logLines;
        /// 求解器胜出的位姿约定。融合点云时必须用同一组解释末端 Pose6d。
        bool hasPoseConvention = false;
        RobotEulerType solvedEulerType = RobotEulerType::FixedRxRyRz;
        bool invertRobotPose = false;
    };

    DetectResult detectChessboard(
        const QString& imagePath,
        const BoardParams& board) const;

    DetectResult detectChessboard(
        const QImage& image,
        const BoardParams& board) const;

    bool estimateMarkerPoint(
        const std::vector<Point2d>& corners,
        const BoardParams& board,
        const RobotCameraIntrinsics& intrinsics,
        Point3d& markerInCamera,
        RobotTransform3d& boardInCamera,
        double& reprojectionError,
        QString& message) const;

    CalibrateResult calibrate(
        CalibrationType type,
        RobotEulerType robotEulerType,
        const std::vector<RobotCalibrationSample>& samples) const;
};

#endif // _ROBOTCAMERACALIBRATION_HAND_EYE_ENGINE_H_
