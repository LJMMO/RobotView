#ifndef _ROBOTCAMERACALIBRATION_CALIBRATION_SESSION_H_
#define _ROBOTCAMERACALIBRATION_CALIBRATION_SESSION_H_
#include "RobotExport.h"

#include "calibration/RobotCalibrationSample.h"
#include "calibration/RobotHandEyeEngine.h"
#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "vision/RobotCameraModel.h"

#include <QJsonObject>
#include <QString>
#include <vector>

class QImage;

class ROBOTCAMERACALIBRATION_API RobotCalibrationSession
{
public:
    void setCalibrationType(CalibrationType type);
    void setBoardParams(const BoardParams& board);
    void setCameraIntrinsics(const RobotCameraIntrinsics& intrinsics);
    void setRobotEulerType(RobotEulerType type);

    CalibrationType calibrationType() const;
    RobotEulerType robotEulerType() const;
    BoardParams boardParams() const;
    RobotCameraIntrinsics cameraIntrinsics() const;
    const std::vector<RobotCalibrationSample>& samples() const;
    RobotTransform3d resultTransform() const;
    RobotHandEyeEngine::CalibrateResult lastResult() const;

    bool detectCornersForImage(
        const QString& imagePath,
        const QImage& sourceImage,
        std::vector<Point2d>& corners,
        QImage& annotatedImage,
        QString& message);
    bool addSample(const QString& imagePath, const Pose6d& robotPose, QString& message);
    bool removeSample(int index);
    void clearSamples();
    void setSamples(const std::vector<RobotCalibrationSample>& samples);
    bool runCalibration(QString& message);
    bool saveProject(const QString& filePath, QString& message) const;
    bool loadProject(const QString& filePath, QString& message);
    QJsonObject saveProjectToJson() const;
    bool loadProjectFromJson(const QJsonObject& root, QString& message);

private:
    bool estimateMarkerPoint(RobotCalibrationSample& sample, QString& message);

    CalibrationType type_ = CalibrationType::EyeInHand;
    RobotEulerType robotEulerType_ = RobotEulerType::FixedRxRyRz;
    BoardParams board_;
    RobotCameraIntrinsics intrinsics_;
    std::vector<RobotCalibrationSample> samples_;
    RobotTransform3d result_;
    RobotHandEyeEngine engine_;
    RobotHandEyeEngine::CalibrateResult lastResult_;
};

#endif // _ROBOTCAMERACALIBRATION_CALIBRATION_SESSION_H_
