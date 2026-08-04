#include "io/RobotProjectSerializer.h"

#include "calibration/RobotHandEyeEngine.h"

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

    RobotTransform3d matrixFromJson(const QJsonArray& array)
    {
        std::array<double, 16> matrix{};
        for (int i = 0; i < 16 && i < array.size(); ++i)
        {
            matrix[i] = array[i].toDouble();
        }
        return RobotTransform3d(matrix);
    }
}

QJsonObject RobotProjectSerializer::saveToJson(
    CalibrationType type,
    const BoardParams& board,
    const RobotCameraIntrinsics& intrinsics,
    const std::vector<RobotCalibrationSample>& samples,
    const RobotTransform3d& result)
{
    QJsonObject root;
    root["version"] = 2;
    root["calibrationType"] = calibrationTypeToString(type);

    QJsonObject boardObject;
    boardObject["squareCols"] = board.cols;
    boardObject["squareRows"] = board.rows;
    boardObject["squareSizeMm"] = board.squareSizeMm;
    root["board"] = boardObject;

    QJsonObject cameraObject;
    cameraObject["fx"] = intrinsics.fx;
    cameraObject["fy"] = intrinsics.fy;
    cameraObject["cx"] = intrinsics.cx;
    cameraObject["cy"] = intrinsics.cy;
    cameraObject["k1"] = intrinsics.k1;
    cameraObject["k2"] = intrinsics.k2;
    cameraObject["p1"] = intrinsics.p1;
    cameraObject["p2"] = intrinsics.p2;
    root["camera"] = cameraObject;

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

        QJsonObject markerObject;
        markerObject["x"] = sample.markerInCamera.x;
        markerObject["y"] = sample.markerInCamera.y;
        markerObject["z"] = sample.markerInCamera.z;
        item["markerInCamera"] = markerObject;
        sampleArray.append(item);
    }
    root["samples"] = sampleArray;
    root["resultMatrix"] = matrixToJson(result);
    return root;
}

bool RobotProjectSerializer::save(
    const QString& filePath,
    CalibrationType type,
    const BoardParams& board,
    const RobotCameraIntrinsics& intrinsics,
    const std::vector<RobotCalibrationSample>& samples,
    const RobotTransform3d& result,
    QString& message)
{
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        message = QStringLiteral("无法写入工程文件。");
        return false;
    }

    file.write(QJsonDocument(saveToJson(type, board, intrinsics, samples, result))
                   .toJson(QJsonDocument::Indented));
    message = QStringLiteral("工程已保存。");
    return true;
}

bool RobotProjectSerializer::load(
    const QString& filePath,
    CalibrationType& type,
    BoardParams& board,
    RobotCameraIntrinsics& intrinsics,
    std::vector<RobotCalibrationSample>& samples,
    RobotTransform3d& result,
    QString& message)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        message = QStringLiteral("无法打开工程文件。");
        return false;
    }

    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    if (!document.isObject())
    {
        message = QStringLiteral("工程文件格式无效。");
        return false;
    }

    return loadFromJson(document.object(), type, board, intrinsics, samples, result, message);
}

bool RobotProjectSerializer::loadFromJson(
    const QJsonObject& root,
    CalibrationType& type,
    BoardParams& board,
    RobotCameraIntrinsics& intrinsics,
    std::vector<RobotCalibrationSample>& samples,
    RobotTransform3d& result,
    QString& message)
{
    type = calibrationTypeFromString(root.value("calibrationType").toString());

    const QJsonObject boardObject = root.value("board").toObject();
    const int version = root.value("version").toInt(1);
    if (boardObject.contains(QStringLiteral("squareCols")))
    {
        board.cols = boardObject.value("squareCols").toInt(10);
        board.rows = boardObject.value("squareRows").toInt(7);
    }
    else if (version < 2)
    {
        board.cols = boardObject.value("cols").toInt(9) + 1;
        board.rows = boardObject.value("rows").toInt(6) + 1;
    }
    else
    {
        board.cols = boardObject.value("cols").toInt(10);
        board.rows = boardObject.value("rows").toInt(7);
    }
    board.squareSizeMm = boardObject.value("squareSizeMm").toDouble(25.0);

    const QJsonObject cameraObject = root.value("camera").toObject();
    intrinsics.fx = cameraObject.value("fx").toDouble(800.0);
    intrinsics.fy = cameraObject.value("fy").toDouble(800.0);
    intrinsics.cx = cameraObject.value("cx").toDouble(320.0);
    intrinsics.cy = cameraObject.value("cy").toDouble(240.0);
    intrinsics.k1 = cameraObject.value("k1").toDouble();
    intrinsics.k2 = cameraObject.value("k2").toDouble();
    intrinsics.p1 = cameraObject.value("p1").toDouble();
    intrinsics.p2 = cameraObject.value("p2").toDouble();

    samples.clear();
    const QJsonArray sampleArray = root.value("samples").toArray();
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
        sample.poseValid = true;
        sample.cornersValid = !sample.corners.empty();

        const QJsonObject markerObject = item.value("markerInCamera").toObject();
        if (markerObject.contains("x"))
        {
            sample.markerInCamera = {
                markerObject.value("x").toDouble(),
                markerObject.value("y").toDouble(),
                markerObject.value("z").toDouble()};
            sample.boardInCamera = RobotTransform3d::fromRt(
                {1, 0, 0, 0, 1, 0, 0, 0, 1},
                {sample.markerInCamera.x, sample.markerInCamera.y, sample.markerInCamera.z});
        }
        else if (!sample.corners.empty())
        {
            RobotHandEyeEngine engine;
            QString estimateMessage;
            if (!engine.estimateMarkerPoint(
                    sample.corners, board, intrinsics, sample.markerInCamera, sample.boardInCamera, sample.reprojectionError, estimateMessage))
            {
                message = QStringLiteral("样本 %1 位姿重建失败: %2").arg(sample.id).arg(estimateMessage);
                return false;
            }
            sample.boardInCamera = RobotTransform3d::fromRt(
                {1, 0, 0, 0, 1, 0, 0, 0, 1},
                {sample.markerInCamera.x, sample.markerInCamera.y, sample.markerInCamera.z});
        }
        samples.push_back(sample);
    }

    result = matrixFromJson(root.value("resultMatrix").toArray());
    message = QStringLiteral("工程已加载。");
    return true;
}
