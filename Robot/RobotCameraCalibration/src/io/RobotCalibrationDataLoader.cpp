#include "io/RobotCalibrationDataLoader.h"

#include "io/RobotCalibrationSettingsStore.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

namespace
{
    Pose6d poseFromArray(const QJsonArray& array)
    {
        Pose6d pose;
        if (array.size() >= 6)
        {
            pose.x = array.at(0).toDouble();
            pose.y = array.at(1).toDouble();
            pose.z = array.at(2).toDouble();
            pose.rx = array.at(3).toDouble();
            pose.ry = array.at(4).toDouble();
            pose.rz = array.at(5).toDouble();
        }
        return pose;
    }

    QJsonArray poseToArray(const Pose6d& pose)
    {
        QJsonArray array;
        array.append(pose.x);
        array.append(pose.y);
        array.append(pose.z);
        array.append(pose.rx);
        array.append(pose.ry);
        array.append(pose.rz);
        return array;
    }

    bool parseCalibrationDataObject(
        const QJsonObject& root,
        const QString& baseDirectory,
        QMap<QString, Pose6d>& bindingsByImagePath,
        QString& message)
    {
        const QJsonArray dataArray = root.value(QStringLiteral("calibration_data")).toArray();
        if (dataArray.isEmpty())
        {
            message = QStringLiteral("标定位姿文件中没有 calibration_data 数据。");
            return false;
        }

        QDir directory(baseDirectory);
        for (const auto& value : dataArray)
        {
            const QJsonObject item = value.toObject();
            const QString imageName = item.value(QStringLiteral("image_name")).toString();
            const Pose6d pose = poseFromArray(item.value(QStringLiteral("robot_pose")).toArray());
            if (imageName.isEmpty())
            {
                continue;
            }

            const QString imagePath = directory.absoluteFilePath(imageName);
            bindingsByImagePath.insert(imagePath, pose);
        }

        message = QStringLiteral("已读取 %1 条图像位姿绑定。").arg(bindingsByImagePath.size());
        return !bindingsByImagePath.isEmpty();
    }
}

QString RobotCalibrationDataLoader::folderDataFilePath(const QString& folderPath)
{
    return QDir(folderPath).absoluteFilePath(QStringLiteral("calibration_data.json"));
}

QString RobotCalibrationDataLoader::globalBindingsFilePath()
{
    return RobotCalibrationSettingsStore::settingsDirectory() + QStringLiteral("/image_pose_bindings.json");
}

bool RobotCalibrationDataLoader::loadFromFolder(
    const QString& folderPath,
    QMap<QString, Pose6d>& bindingsByImagePath,
    QString& message)
{
    const QString filePath = folderDataFilePath(folderPath);
    QFile file(filePath);
    if (!file.exists())
    {
        message = QStringLiteral("未找到 calibration_data.json。");
        return false;
    }

    if (!file.open(QIODevice::ReadOnly))
    {
        message = QStringLiteral("无法读取 calibration_data.json。");
        return false;
    }

    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    if (!document.isObject())
    {
        message = QStringLiteral("calibration_data.json 格式无效。");
        return false;
    }

    bindingsByImagePath.clear();
    return parseCalibrationDataObject(document.object(), folderPath, bindingsByImagePath, message);
}

bool RobotCalibrationDataLoader::saveToFolder(
    const QString& folderPath,
    const QStringList& imagePaths,
    const QMap<QString, Pose6d>& bindingsByImagePath,
    QString& message)
{
    QJsonArray dataArray;
    for (const QString& imagePath : imagePaths)
    {
        if (!bindingsByImagePath.contains(imagePath))
        {
            continue;
        }

        QJsonObject item;
        item[QStringLiteral("image_name")] = QFileInfo(imagePath).fileName();
        item[QStringLiteral("robot_pose")] = poseToArray(bindingsByImagePath.value(imagePath));
        dataArray.append(item);
    }

    QJsonObject root;
    root[QStringLiteral("calibration_data")] = dataArray;

    const QString filePath = folderDataFilePath(folderPath);
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        message = QStringLiteral("无法写入 calibration_data.json。");
        return false;
    }

    file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    message = filePath;
    return true;
}

bool RobotCalibrationDataLoader::loadGlobalBindings(
    QMap<QString, Pose6d>& bindingsByImagePath,
    QString& message)
{
    const QString filePath = globalBindingsFilePath();
    QFile file(filePath);
    if (!file.exists())
    {
        return false;
    }

    if (!file.open(QIODevice::ReadOnly))
    {
        message = QStringLiteral("无法读取 image_pose_bindings.json。");
        return false;
    }

    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    if (!document.isObject())
    {
        message = QStringLiteral("image_pose_bindings.json 格式无效。");
        return false;
    }

    const QJsonArray bindingsArray = document.object().value(QStringLiteral("bindings")).toArray();
    for (const auto& value : bindingsArray)
    {
        const QJsonObject item = value.toObject();
        const QString imagePath = item.value(QStringLiteral("imagePath")).toString();
        const Pose6d pose = poseFromArray(item.value(QStringLiteral("robot_pose")).toArray());
        if (!imagePath.isEmpty())
        {
            bindingsByImagePath.insert(imagePath, pose);
        }
    }

    message = filePath;
    return true;
}

bool RobotCalibrationDataLoader::saveGlobalBindings(
    const QMap<QString, Pose6d>& bindingsByImagePath,
    QString& message)
{
    QDir dir;
    if (!dir.mkpath(RobotCalibrationSettingsStore::settingsDirectory()))
    {
        message = QStringLiteral("无法创建位姿绑定目录。");
        return false;
    }

    QJsonArray bindingsArray;
    for (auto it = bindingsByImagePath.constBegin(); it != bindingsByImagePath.constEnd(); ++it)
    {
        QJsonObject item;
        item[QStringLiteral("imagePath")] = it.key();
        item[QStringLiteral("robot_pose")] = poseToArray(it.value());
        bindingsArray.append(item);
    }

    QJsonObject root;
    root[QStringLiteral("version")] = 1;
    root[QStringLiteral("bindings")] = bindingsArray;

    const QString filePath = globalBindingsFilePath();
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        message = QStringLiteral("无法写入 image_pose_bindings.json。");
        return false;
    }

    file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    message = filePath;
    return true;
}
