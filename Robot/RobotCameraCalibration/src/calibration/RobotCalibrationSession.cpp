#include "calibration/RobotCalibrationSession.h"

#include "io/RobotProjectSerializer.h"

#include <QFileInfo>
#include <QImage>

void RobotCalibrationSession::setCalibrationType(CalibrationType type)
{
    type_ = type;
}

void RobotCalibrationSession::setBoardParams(const BoardParams& board)
{
    board_ = board;
}

void RobotCalibrationSession::setCameraIntrinsics(const RobotCameraIntrinsics& intrinsics)
{
    intrinsics_ = intrinsics;
}

void RobotCalibrationSession::setRobotEulerType(RobotEulerType type)
{
    robotEulerType_ = type;
}

CalibrationType RobotCalibrationSession::calibrationType() const
{
    return type_;
}

RobotEulerType RobotCalibrationSession::robotEulerType() const
{
    return robotEulerType_;
}

BoardParams RobotCalibrationSession::boardParams() const
{
    return board_;
}

RobotCameraIntrinsics RobotCalibrationSession::cameraIntrinsics() const
{
    return intrinsics_;
}

const std::vector<RobotCalibrationSample>& RobotCalibrationSession::samples() const
{
    return samples_;
}

RobotTransform3d RobotCalibrationSession::resultTransform() const
{
    return result_;
}

RobotHandEyeEngine::CalibrateResult RobotCalibrationSession::lastResult() const
{
    return lastResult_;
}

bool RobotCalibrationSession::detectCornersForImage(
    const QString& imagePath,
    const QImage& sourceImage,
    std::vector<Point2d>& corners,
    QImage& annotatedImage,
    QString& message)
{
    const auto result = sourceImage.isNull()
        ? engine_.detectChessboard(imagePath, board_)
        : engine_.detectChessboard(sourceImage, board_);
    if (!result.success)
    {
        message = result.message;
        return false;
    }

    corners = result.corners;
    annotatedImage = result.annotatedImage;
    message = result.message;
    return true;
}

bool RobotCalibrationSession::estimateMarkerPoint(RobotCalibrationSample& sample, QString& message)
{
    double reprojectionError = 0.0;
    Point3d markerPoint;
    if (!engine_.estimateMarkerPoint(
            sample.corners, board_, intrinsics_, markerPoint, sample.boardInCamera, reprojectionError, message))
    {
        return false;
    }

    sample.markerInCamera = markerPoint;
    sample.reprojectionError = reprojectionError;
    sample.cornersValid = true;
    return true;
}

bool RobotCalibrationSession::addSample(const QString& imagePath, const Pose6d& robotPose, QString& message)
{
    RobotCalibrationSample sample;
    sample.id = static_cast<int>(samples_.size()) + 1;
    sample.type = type_;
    sample.imagePath = imagePath;
    sample.robotPose = robotPose;
    sample.poseValid = true;

    QImage annotated;
    if (!detectCornersForImage(imagePath, QImage(), sample.corners, annotated, message))
    {
        return false;
    }

    if (!estimateMarkerPoint(sample, message))
    {
        return false;
    }

    sample.status = QStringLiteral("已采集");
    samples_.push_back(sample);
    message = QStringLiteral("样本 %1 添加成功。").arg(sample.id);
    return true;
}

bool RobotCalibrationSession::removeSample(int index)
{
    if (index < 0 || index >= static_cast<int>(samples_.size()))
    {
        return false;
    }

    samples_.erase(samples_.begin() + index);
    for (int i = 0; i < static_cast<int>(samples_.size()); ++i)
    {
        samples_[i].id = i + 1;
    }
    return true;
}

void RobotCalibrationSession::clearSamples()
{
    samples_.clear();
}

void RobotCalibrationSession::setSamples(const std::vector<RobotCalibrationSample>& samples)
{
    samples_ = samples;
}

bool RobotCalibrationSession::runCalibration(QString& message)
{
    lastResult_ = RobotHandEyeEngine::CalibrateResult{};
    lastResult_.logLines.append(QStringLiteral("========== 开始手眼标定 =========="));
    lastResult_.logLines.append(
        QStringLiteral("[0/5 参数] 类型=%1, 欧拉角=%2, 标定板=%3x%4 方格, 边长=%5 mm")
            .arg(calibrationTypeToString(type_))
            .arg(robotEulerTypeDisplayName(robotEulerType_))
            .arg(board_.cols)
            .arg(board_.rows)
            .arg(board_.squareSizeMm, 0, 'f', 4));
    lastResult_.logLines.append(
        QStringLiteral("[0/5 参数] 内参 fx=%1 fy=%2 cx=%3 cy=%4")
            .arg(intrinsics_.fx, 0, 'f', 4)
            .arg(intrinsics_.fy, 0, 'f', 4)
            .arg(intrinsics_.cx, 0, 'f', 4)
            .arg(intrinsics_.cy, 0, 'f', 4));

    if (samples_.size() < 5)
    {
        message = QStringLiteral("参考手眼算法至少需要 5 组样本。");
        lastResult_.logLines.append(QStringLiteral("[1/5 视觉重算] 失败: 样本总数=%1").arg(samples_.size()));
        lastResult_.message = message;
        return false;
    }

    lastResult_.logLines.append(
        QStringLiteral("[1/5 视觉重算] 开始，样本总数=%1").arg(samples_.size()));
    for (auto& sample : samples_)
    {
        if (!sample.cornersValid || sample.corners.empty())
        {
            lastResult_.logLines.append(
                QStringLiteral("[1/5 视觉重算] 跳过样本 %1: 角点无效").arg(sample.id));
            continue;
        }

        QString estimateMessage;
        if (!estimateMarkerPoint(sample, estimateMessage))
        {
            message = QStringLiteral("样本 %1 视觉点重算失败: %2").arg(sample.id).arg(estimateMessage);
            lastResult_.logLines.append(
                QStringLiteral("[1/5 视觉重算] 失败: 样本 %1 (%2), %3")
                    .arg(sample.id)
                    .arg(QFileInfo(sample.imagePath).fileName())
                    .arg(estimateMessage));
            lastResult_.message = message;
            return false;
        }

        lastResult_.logLines.append(
            QStringLiteral("[1/5 视觉重算] 样本 %1 (%2): marker=(%3,%4,%5) mm, reproj=%6 px")
                .arg(sample.id)
                .arg(QFileInfo(sample.imagePath).fileName())
                .arg(sample.markerInCamera.x, 0, 'f', 2)
                .arg(sample.markerInCamera.y, 0, 'f', 2)
                .arg(sample.markerInCamera.z, 0, 'f', 2)
                .arg(sample.reprojectionError, 0, 'f', 3));
    }
    lastResult_.logLines.append(QStringLiteral("[1/5 视觉重算] 完成"));

    const QStringList sessionLogs = lastResult_.logLines;
    const RobotHandEyeEngine::CalibrateResult engineResult = engine_.calibrate(type_, robotEulerType_, samples_);
    lastResult_ = engineResult;
    lastResult_.logLines = sessionLogs + engineResult.logLines;

    if (!lastResult_.success)
    {
        message = lastResult_.message;
        return false;
    }

    result_ = lastResult_.transform;
    for (auto& sample : samples_)
    {
        sample.status = QStringLiteral("已标定");
    }

    message = QStringLiteral("%1\n平均样本残差: %2 mm")
                  .arg(lastResult_.message)
                  .arg(lastResult_.meanSampleErrorMm, 0, 'f', 4);
    return true;
}

bool RobotCalibrationSession::saveProject(const QString& filePath, QString& message) const
{
    return RobotProjectSerializer::save(filePath, type_, board_, intrinsics_, samples_, result_, message);
}

bool RobotCalibrationSession::loadProject(const QString& filePath, QString& message)
{
    CalibrationType type;
    BoardParams board;
    RobotCameraIntrinsics intrinsics;
    std::vector<RobotCalibrationSample> samples;
    RobotTransform3d result;

    if (!RobotProjectSerializer::load(filePath, type, board, intrinsics, samples, result, message))
    {
        return false;
    }

    type_ = type;
    board_ = board;
    intrinsics_ = intrinsics;
    samples_ = samples;
    result_ = result;
    return true;
}

QJsonObject RobotCalibrationSession::saveProjectToJson() const
{
    return RobotProjectSerializer::saveToJson(type_, board_, intrinsics_, samples_, result_);
}

bool RobotCalibrationSession::loadProjectFromJson(const QJsonObject& root, QString& message)
{
    CalibrationType type;
    BoardParams board;
    RobotCameraIntrinsics intrinsics;
    std::vector<RobotCalibrationSample> samples;
    RobotTransform3d result;

    if (!RobotProjectSerializer::loadFromJson(root, type, board, intrinsics, samples, result, message))
    {
        return false;
    }

    type_ = type;
    board_ = board;
    intrinsics_ = intrinsics;
    samples_ = samples;
    result_ = result;
    return true;
}
