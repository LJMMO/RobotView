#include "io/RobotCalibrationSampleStore.h"

#include "core/RobotTransform3d.h"
#include "io/RobotCalibrationSettingsStore.h"

#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

namespace
{
    QJsonObject poseToJson(const Pose6d& pose)
    {
        QJsonObject object;
        object["x"] = pose.x;
        object["y"] = pose.y;
        object["z"] = pose.z;
        object["rx"] = pose.rx;
        object["ry"] = pose.ry;
        object["rz"] = pose.rz;
        return object;
    }

    Pose6d poseFromJson(const QJsonObject& object)
    {
        Pose6d pose;
        pose.x = object.value("x").toDouble();
        pose.y = object.value("y").toDouble();
        pose.z = object.value("z").toDouble();
        pose.rx = object.value("rx").toDouble();
        pose.ry = object.value("ry").toDouble();
        pose.rz = object.value("rz").toDouble();
        return pose;
    }

    QJsonArray cornersToJson(const std::vector<Point2d>& corners)
    {
        QJsonArray array;
        for (const auto& corner : corners)
        {
            QJsonObject point;
            point["x"] = corner.x;
            point["y"] = corner.y;
            array.append(point);
        }
        return array;
    }

    std::vector<Point2d> cornersFromJson(const QJsonArray& array)
    {
        std::vector<Point2d> corners;
        corners.reserve(array.size());
        for (const auto& value : array)
        {
            const QJsonObject point = value.toObject();
            corners.push_back({point.value("x").toDouble(), point.value("y").toDouble()});
        }
        return corners;
    }

    bool parseSampleDocument(
        const QJsonDocument& document,
        CalibrationType& type,
        std::vector<RobotCalibrationSample>& samples,
        QString& message)
    {
        if (!document.isObject())
        {
            message = QStringLiteral("样本文件格式无效。");
            return false;
        }

        const QJsonObject root = document.object();
        type = calibrationTypeFromString(root.value("calibrationType").toString());
        samples.clear();

        const QJsonArray sampleArray = root.value("samples").toArray();
        samples.reserve(sampleArray.size());
        for (const auto& value : sampleArray)
        {
            const QJsonObject item = value.toObject();
            RobotCalibrationSample sample;
            sample.id = item.value("id").toInt();
            sample.type = type;
            sample.imagePath = item.value("imagePath").toString();
            sample.robotPose = poseFromJson(item.value("robotPose").toObject());
            sample.corners = cornersFromJson(item.value("corners").toArray());
            sample.reprojectionError = item.value("reprojectionError").toDouble();
            sample.status = item.value("status").toString();
            sample.cornersValid = item.value("cornersValid").toBool(!sample.corners.empty());
            sample.poseValid = item.value("poseValid").toBool(true);

            const QJsonObject markerObject = item.value("markerInCamera").toObject();
            sample.markerInCamera = {
                markerObject.value("x").toDouble(),
                markerObject.value("y").toDouble(),
                markerObject.value("z").toDouble()};
            sample.boardInCamera = RobotTransform3d::fromRt(
                {1, 0, 0, 0, 1, 0, 0, 0, 1},
                {sample.markerInCamera.x, sample.markerInCamera.y, sample.markerInCamera.z});
            samples.push_back(sample);
        }

        return true;
    }
}

QString RobotCalibrationSampleStore::sampleFilePath()
{
    return RobotCalibrationSettingsStore::settingsDirectory() + QStringLiteral("/calibration_samples.json");
}

bool RobotCalibrationSampleStore::save(
    CalibrationType type,
    const std::vector<RobotCalibrationSample>& samples,
    QString& message)
{
    QDir dir;
    if (!dir.mkpath(RobotCalibrationSettingsStore::settingsDirectory()))
    {
        message = QStringLiteral("无法创建样本存储目录。");
        return false;
    }

    QJsonObject root;
    root["version"] = 1;
    root["calibrationType"] = calibrationTypeToString(type);

    QJsonArray sampleArray;
    for (const auto& sample : samples)
    {
        QJsonObject item;
        item["id"] = sample.id;
        item["imagePath"] = sample.imagePath;
        item["robotPose"] = poseToJson(sample.robotPose);
        item["corners"] = cornersToJson(sample.corners);
        item["reprojectionError"] = sample.reprojectionError;
        item["status"] = sample.status;
        item["cornersValid"] = sample.cornersValid;
        item["poseValid"] = sample.poseValid;

        QJsonObject markerObject;
        markerObject["x"] = sample.markerInCamera.x;
        markerObject["y"] = sample.markerInCamera.y;
        markerObject["z"] = sample.markerInCamera.z;
        item["markerInCamera"] = markerObject;
        sampleArray.append(item);
    }
    root["samples"] = sampleArray;

    QFile file(sampleFilePath());
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        message = QStringLiteral("无法写入样本文件。");
        return false;
    }

    file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    message = sampleFilePath();
    return true;
}

bool RobotCalibrationSampleStore::load(
    CalibrationType& type,
    std::vector<RobotCalibrationSample>& samples,
    QString& message)
{
    QFile file(sampleFilePath());
    if (!file.exists())
    {
        message = QStringLiteral("样本文件不存在。");
        return false;
    }

    if (!file.open(QIODevice::ReadOnly))
    {
        message = QStringLiteral("无法读取样本文件。");
        return false;
    }

    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    if (!parseSampleDocument(document, type, samples, message))
    {
        return false;
    }

    message = sampleFilePath();
    return true;
}
