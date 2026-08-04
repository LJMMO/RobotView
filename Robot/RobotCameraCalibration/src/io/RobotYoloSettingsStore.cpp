#include "io/RobotYoloSettingsStore.h"

#include "io/RobotCalibrationSettingsStore.h"

#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>

namespace
{
    QJsonObject intrinsicsToJson(const RobotCameraIntrinsics& intrinsics)
    {
        QJsonObject object;
        object.insert(QStringLiteral("fx"), intrinsics.fx);
        object.insert(QStringLiteral("fy"), intrinsics.fy);
        object.insert(QStringLiteral("cx"), intrinsics.cx);
        object.insert(QStringLiteral("cy"), intrinsics.cy);
        return object;
    }

    RobotCameraIntrinsics intrinsicsFromJson(const QJsonObject& object, const RobotCameraIntrinsics& defaults)
    {
        RobotCameraIntrinsics intrinsics = defaults;
        intrinsics.fx = object.value(QStringLiteral("fx")).toDouble(intrinsics.fx);
        intrinsics.fy = object.value(QStringLiteral("fy")).toDouble(intrinsics.fy);
        intrinsics.cx = object.value(QStringLiteral("cx")).toDouble(intrinsics.cx);
        intrinsics.cy = object.value(QStringLiteral("cy")).toDouble(intrinsics.cy);
        return intrinsics;
    }
}

QString RobotYoloSettingsStore::settingsFilePath()
{
    return QDir(RobotCalibrationSettingsStore::settingsDirectory())
        .filePath(QStringLiteral("yolo_settings.json"));
}

bool RobotYoloSettingsStore::ensureDirectoryExists()
{
    return RobotCalibrationSettingsStore::ensureDirectoryExists();
}

bool RobotYoloSettingsStore::save(const RobotYoloUiSettings& settings)
{
    if (!ensureDirectoryExists())
    {
        return false;
    }

    QJsonObject root;
    root.insert(QStringLiteral("intrinsics"), intrinsicsToJson(settings.intrinsics));
    root.insert(QStringLiteral("depthScale"), settings.depthScale);

    QFile file(settingsFilePath());
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        return false;
    }

    file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    return true;
}

bool RobotYoloSettingsStore::load(RobotYoloUiSettings& settings)
{
    settings = RobotYoloUiSettings();

    QFile file(settingsFilePath());
    if (!file.exists() || !file.open(QIODevice::ReadOnly))
    {
        return false;
    }

    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    if (!document.isObject())
    {
        return false;
    }

    const QJsonObject root = document.object();
    settings.intrinsics = intrinsicsFromJson(
        root.value(QStringLiteral("intrinsics")).toObject(),
        settings.intrinsics);
    settings.depthScale = root.value(QStringLiteral("depthScale")).toDouble(settings.depthScale);
    if (settings.depthScale <= 0.0 || settings.depthScale > 1.0)
    {
        settings.depthScale = 0.001;
    }
    return true;
}
