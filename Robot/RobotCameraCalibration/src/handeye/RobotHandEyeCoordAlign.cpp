#include "handeye/RobotHandEyeCoordAlign.h"

#include "io/RobotCalibrationResultStore.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

namespace
{
    RobotTransform3d transformFromJsonMatrix(const QJsonArray& array)
    {
        if (array.size() != 16)
        {
            return RobotTransform3d::identity();
        }
        std::array<double, 16> values{};
        for (int index = 0; index < 16; ++index)
        {
            values[static_cast<size_t>(index)] = array.at(index).toDouble();
        }
        return RobotTransform3d(values);
    }

    RobotTransform3d scaleTranslation(const RobotTransform3d& transform, double scale)
    {
        Pose6d pose = transform.toPose();
        pose.x *= scale;
        pose.y *= scale;
        pose.z *= scale;
        return RobotTransform3d::fromPose(pose);
    }
}

bool RobotHandEyeCoordAlign::loadLatest(RobotHandEyeCalibrationData& data, QString* errorMessage)
{
    data = RobotHandEyeCalibrationData{};
    const QString filePath = RobotCalibrationResultStore::latestResultFilePath();
    data.sourcePath = filePath;

    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("未找到手眼标定结果: %1").arg(filePath);
        }
        return false;
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject())
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("手眼标定 JSON 解析失败: %1").arg(parseError.errorString());
        }
        return false;
    }

    const QJsonObject root = document.object();
    data.calibrationType = calibrationTypeFromString(root.value(QStringLiteral("calibrationType")).toString());
    data.storedTransform = transformFromJsonMatrix(root.value(QStringLiteral("resultMatrix")).toArray());
    data.loaded = true;
    data.message = root.value(QStringLiteral("message")).toString();
    return true;
}

RobotTransform3d RobotHandEyeCoordAlign::storedTransformInMeters(const RobotTransform3d& storedTransform)
{
    return scaleTranslation(storedTransform, 0.001);
}

RobotTransform3d RobotHandEyeCoordAlign::cameraToRobotBase(
    const RobotHandEyeCalibrationData& data,
    const RobotTransform3d& gripperInBaseMeters)
{
    if (!data.loaded)
    {
        return RobotTransform3d::identity();
    }

    const RobotTransform3d storedMeters = storedTransformInMeters(data.storedTransform);
    if (data.calibrationType == CalibrationType::EyeToHand)
    {
        return storedMeters;
    }

    return gripperInBaseMeters.multiply(storedMeters);
}

RobotTransform3d RobotHandEyeCoordAlign::baseTransformForCameraAlignedScene(
    const RobotHandEyeCalibrationData& data,
    const RobotTransform3d& gripperInBaseMeters)
{
    return cameraToRobotBase(data, gripperInBaseMeters).inverse();
}

RobotTransform3d RobotHandEyeCoordAlign::openCvCameraToOsgDisplay()
{
    Pose6d flip;
    flip.rx = 180.0;
    return RobotTransform3d::fromPose(flip);
}
