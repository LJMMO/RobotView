#ifndef _ROBOTCAMERACALIBRATION_PROJECT_SERIALIZER_H_
#define _ROBOTCAMERACALIBRATION_PROJECT_SERIALIZER_H_
#include "RobotExport.h"

#include "calibration/RobotCalibrationSample.h"
#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "vision/RobotCameraModel.h"

#include <QJsonObject>
#include <QString>
#include <vector>

class ROBOTCAMERACALIBRATION_API RobotProjectSerializer
{
public:
    // JSON 级接口：文件版与 .jun 工程包共用同一份结构。
    static QJsonObject saveToJson(
        CalibrationType type,
        const BoardParams& board,
        const RobotCameraIntrinsics& intrinsics,
        const std::vector<RobotCalibrationSample>& samples,
        const RobotTransform3d& result);

    static bool loadFromJson(
        const QJsonObject& root,
        CalibrationType& type,
        BoardParams& board,
        RobotCameraIntrinsics& intrinsics,
        std::vector<RobotCalibrationSample>& samples,
        RobotTransform3d& result,
        QString& message);

    static bool save(
        const QString& filePath,
        CalibrationType type,
        const BoardParams& board,
        const RobotCameraIntrinsics& intrinsics,
        const std::vector<RobotCalibrationSample>& samples,
        const RobotTransform3d& result,
        QString& message);

    static bool load(
        const QString& filePath,
        CalibrationType& type,
        BoardParams& board,
        RobotCameraIntrinsics& intrinsics,
        std::vector<RobotCalibrationSample>& samples,
        RobotTransform3d& result,
        QString& message);
};

#endif // _ROBOTCAMERACALIBRATION_PROJECT_SERIALIZER_H_
