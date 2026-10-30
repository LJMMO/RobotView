#include "io/RobotCalibrationSettingsStore.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>

QString RobotCalibrationSettingsStore::settingsDirectory()
{
    QDir appDir(QCoreApplication::applicationDirPath());
    return appDir.filePath(QStringLiteral("../resource/calibration"));
}

QString RobotCalibrationSettingsStore::settingsFilePath()
{
    return settingsDirectory() + QStringLiteral("/settings.json");
}

bool RobotCalibrationSettingsStore::ensureDirectoryExists()
{
    QDir dir;
    return dir.mkpath(settingsDirectory());
}

bool RobotCalibrationSettingsStore::save(const RobotCalibrationUiSettings& settings)
{
    if (!ensureDirectoryExists())
    {
        return false;
    }

    QJsonObject root;
    root["version"] = 3;
    root["calibrationType"] = calibrationTypeToString(settings.calibrationType);
    root["robotEulerType"] = robotEulerTypeToString(settings.robotEulerType);

    QJsonObject boardObject;
    boardObject["squareCols"] = settings.board.cols;
    boardObject["squareRows"] = settings.board.rows;
    boardObject["squareSizeMm"] = settings.board.squareSizeMm;
    root["board"] = boardObject;

    QJsonObject cameraObject;
    cameraObject["fx"] = settings.intrinsics.fx;
    cameraObject["fy"] = settings.intrinsics.fy;
    cameraObject["cx"] = settings.intrinsics.cx;
    cameraObject["cy"] = settings.intrinsics.cy;
    cameraObject["k1"] = settings.intrinsics.k1;
    cameraObject["k2"] = settings.intrinsics.k2;
    cameraObject["p1"] = settings.intrinsics.p1;
    cameraObject["p2"] = settings.intrinsics.p2;
    root["camera"] = cameraObject;

    root["lastImagePath"] = settings.lastImagePath;

    QFile file(settingsFilePath());
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        return false;
    }

    file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    return true;
}

bool RobotCalibrationSettingsStore::load(RobotCalibrationUiSettings& settings)
{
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
    settings.calibrationType = calibrationTypeFromString(root.value("calibrationType").toString());

    const QJsonObject boardObject = root.value("board").toObject();
    const int version = root.value("version").toInt(1);
    if (boardObject.contains(QStringLiteral("squareCols")))
    {
        settings.board.cols = boardObject.value("squareCols").toInt(settings.board.cols);
        settings.board.rows = boardObject.value("squareRows").toInt(settings.board.rows);
    }
    else if (version < 2)
    {
        settings.board.cols = boardObject.value("cols").toInt(9) + 1;
        settings.board.rows = boardObject.value("rows").toInt(6) + 1;
    }
    else
    {
        settings.board.cols = boardObject.value("cols").toInt(settings.board.cols);
        settings.board.rows = boardObject.value("rows").toInt(settings.board.rows);
    }
    settings.board.squareSizeMm = boardObject.value("squareSizeMm").toDouble(settings.board.squareSizeMm);

    const QJsonObject cameraObject = root.value("camera").toObject();
    settings.intrinsics.fx = cameraObject.value("fx").toDouble(settings.intrinsics.fx);
    settings.intrinsics.fy = cameraObject.value("fy").toDouble(settings.intrinsics.fy);
    settings.intrinsics.cx = cameraObject.value("cx").toDouble(settings.intrinsics.cx);
    settings.intrinsics.cy = cameraObject.value("cy").toDouble(settings.intrinsics.cy);
    settings.intrinsics.k1 = cameraObject.value("k1").toDouble(settings.intrinsics.k1);
    settings.intrinsics.k2 = cameraObject.value("k2").toDouble(settings.intrinsics.k2);
    settings.intrinsics.p1 = cameraObject.value("p1").toDouble(settings.intrinsics.p1);
    settings.intrinsics.p2 = cameraObject.value("p2").toDouble(settings.intrinsics.p2);

    if (root.contains(QStringLiteral("robotEulerType")))
    {
        settings.robotEulerType = robotEulerTypeFromString(root.value("robotEulerType").toString());
    }
    else
    {
        settings.robotEulerType = RobotEulerType::FixedRxRyRz;
    }

    settings.lastImagePath = root.value("lastImagePath").toString();
    return true;
}
