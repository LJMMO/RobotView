#include "io/RobotCalibrationResultStore.h"

#include "io/RobotCalibrationSettingsStore.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

namespace
{
    QJsonArray matrixToJson(const RobotTransform3d& transform)
    {
        const auto matrix = transform.matrix();
        QJsonArray array;
        for (double value : matrix)
        {
            array.append(value);
        }
        return array;
    }
}

QString RobotCalibrationResultStore::resultDirectory()
{
    return RobotCalibrationSettingsStore::settingsDirectory();
}

QString RobotCalibrationResultStore::latestResultFilePath()
{
    return resultDirectory() + QStringLiteral("/calibration_result.json");
}

bool RobotCalibrationResultStore::saveLatest(
    CalibrationType type,
    const RobotTransform3d& transform,
    const RobotHandEyeEngine::CalibrateResult& result,
    int sampleCount,
    QString& message)
{
    QDir dir;
    if (!dir.mkpath(resultDirectory()))
    {
        message = QStringLiteral("无法创建标定结果目录。");
        return false;
    }

    QJsonObject root;
    root["version"] = 1;
    root["timestamp"] = QDateTime::currentDateTime().toString(Qt::ISODate);
    root["calibrationType"] = calibrationTypeToString(type);
    root["sampleCount"] = sampleCount;
    root["success"] = result.success;
    root["message"] = result.message;
    root["meanSampleErrorMm"] = result.meanSampleErrorMm;
    root["maxSampleErrorMm"] = result.maxSampleErrorMm;
    root["translationErrorMm"] = result.translationErrorMm;
    root["rotationErrorDeg"] = result.rotationErrorDeg;
    root["resultMatrix"] = matrixToJson(transform);
    if (result.hasPoseConvention)
    {
        root["eulerType"] = robotEulerTypeToString(result.solvedEulerType);
        root["invertRobot"] = result.invertRobotPose;
    }

    QJsonArray sampleErrors;
    for (double error : result.sampleErrors)
    {
        sampleErrors.append(error);
    }
    root["sampleErrors"] = sampleErrors;

    QFile file(latestResultFilePath());
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        message = QStringLiteral("无法写入标定结果文件。");
        return false;
    }

    file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    message = latestResultFilePath();
    return true;
}
