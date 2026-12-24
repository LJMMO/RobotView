#include "calibration/RobotDepthColorAlignSession.h"

#include "io/RobotCalibrationSettingsStore.h"
#include "vision/RobotColorImageLoader.h"
#include "vision/RobotDepthPointCloudBuilder.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryFile>

namespace
{
QJsonObject intrinsicsToJson(const RobotCameraIntrinsics& intrinsics)
{
    QJsonObject object;
    object.insert(QStringLiteral("fx"), intrinsics.fx);
    object.insert(QStringLiteral("fy"), intrinsics.fy);
    object.insert(QStringLiteral("cx"), intrinsics.cx);
    object.insert(QStringLiteral("cy"), intrinsics.cy);
    object.insert(QStringLiteral("k1"), intrinsics.k1);
    object.insert(QStringLiteral("k2"), intrinsics.k2);
    object.insert(QStringLiteral("p1"), intrinsics.p1);
    object.insert(QStringLiteral("p2"), intrinsics.p2);
    return object;
}

RobotCameraIntrinsics intrinsicsFromJson(const QJsonObject& object)
{
    RobotCameraIntrinsics intrinsics;
    intrinsics.fx = object.value(QStringLiteral("fx")).toDouble(intrinsics.fx);
    intrinsics.fy = object.value(QStringLiteral("fy")).toDouble(intrinsics.fy);
    intrinsics.cx = object.value(QStringLiteral("cx")).toDouble(intrinsics.cx);
    intrinsics.cy = object.value(QStringLiteral("cy")).toDouble(intrinsics.cy);
    intrinsics.k1 = object.value(QStringLiteral("k1")).toDouble(0.0);
    intrinsics.k2 = object.value(QStringLiteral("k2")).toDouble(0.0);
    intrinsics.p1 = object.value(QStringLiteral("p1")).toDouble(0.0);
    intrinsics.p2 = object.value(QStringLiteral("p2")).toDouble(0.0);
    return intrinsics;
}

QJsonArray pointsToJson(const std::vector<cv::Point2f>& points)
{
    QJsonArray array;
    for (const cv::Point2f& point : points)
    {
        QJsonObject item;
        item.insert(QStringLiteral("x"), point.x);
        item.insert(QStringLiteral("y"), point.y);
        array.append(item);
    }
    return array;
}

std::vector<cv::Point2f> pointsFromJson(const QJsonArray& array)
{
    std::vector<cv::Point2f> points;
    points.reserve(static_cast<size_t>(array.size()));
    for (const QJsonValue& value : array)
    {
        const QJsonObject item = value.toObject();
        points.emplace_back(
            static_cast<float>(item.value(QStringLiteral("x")).toDouble()),
            static_cast<float>(item.value(QStringLiteral("y")).toDouble()));
    }
    return points;
}

bool loadDepthImageRobust(const QString& path, cv::Mat& depthImage, QString& errorMessage)
{
    if (RobotDepthPointCloudBuilder::loadDepthImage(path, depthImage, errorMessage))
    {
        return true;
    }

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
    {
        return false;
    }
    const QByteArray bytes = file.readAll();
    const QString suffix = QFileInfo(path).suffix();
    QTemporaryFile temp(QDir::temp().filePath(QStringLiteral("rv_depth_align_XXXXXX.") + suffix));
    temp.setAutoRemove(true);
    if (!temp.open())
    {
        return false;
    }
    if (temp.write(bytes) != bytes.size())
    {
        return false;
    }
    temp.flush();
    return RobotDepthPointCloudBuilder::loadDepthImage(temp.fileName(), depthImage, errorMessage);
}
}

void RobotDepthColorAlignSession::setColorIntrinsics(const RobotCameraIntrinsics& intrinsics)
{
    colorIntrinsics_ = intrinsics;
    syncDepthIntrinsicsFromColor();
}

void RobotDepthColorAlignSession::setDepthIntrinsics(const RobotCameraIntrinsics& intrinsics)
{
    if (depthSameAsColor_)
    {
        depthIntrinsics_ = colorIntrinsics_;
        return;
    }
    depthIntrinsics_ = intrinsics;
}

void RobotDepthColorAlignSession::setDepthSameAsColor(bool same)
{
    depthSameAsColor_ = same;
    syncDepthIntrinsicsFromColor();
}

void RobotDepthColorAlignSession::setBoardParams(const BoardParams& board)
{
    board_ = board;
}

void RobotDepthColorAlignSession::setDepthMmScale(double scale)
{
    depthMmScale_ = scale;
}

void RobotDepthColorAlignSession::setFolderPath(const QString& folderPath)
{
    folderPath_ = folderPath;
}

RobotCameraIntrinsics RobotDepthColorAlignSession::colorIntrinsics() const
{
    return colorIntrinsics_;
}

RobotCameraIntrinsics RobotDepthColorAlignSession::depthIntrinsics() const
{
    return depthSameAsColor_ ? colorIntrinsics_ : depthIntrinsics_;
}

bool RobotDepthColorAlignSession::depthSameAsColor() const
{
    return depthSameAsColor_;
}

BoardParams RobotDepthColorAlignSession::boardParams() const
{
    return board_;
}

double RobotDepthColorAlignSession::depthMmScale() const
{
    return depthMmScale_;
}

QString RobotDepthColorAlignSession::folderPath() const
{
    return folderPath_;
}

const std::vector<RobotDepthColorAlignPose>& RobotDepthColorAlignSession::poses() const
{
    return poses_;
}

int RobotDepthColorAlignSession::currentIndex() const
{
    return currentIndex_;
}

RobotDepthColorExtrinsics RobotDepthColorAlignSession::extrinsics() const
{
    return extrinsics_;
}

void RobotDepthColorAlignSession::clear()
{
    folderPath_.clear();
    poses_.clear();
    currentIndex_ = -1;
    extrinsics_ = {};
}

bool RobotDepthColorAlignSession::addPose(const QString& colorPath, const QString& depthPath, QString& message)
{
    message.clear();
    if (colorPath.isEmpty() || depthPath.isEmpty())
    {
        message = QStringLiteral("彩色图和深度图路径都不能为空。");
        return false;
    }
    RobotDepthColorAlignPose pose;
    pose.colorPath = colorPath;
    pose.depthPath = depthPath;
    pose.statusText = QStringLiteral("未检测");
    poses_.push_back(pose);
    currentIndex_ = static_cast<int>(poses_.size()) - 1;
    extrinsics_ = {};
    message = QStringLiteral("已加入姿态组。");
    return true;
}

QString RobotDepthColorAlignSession::pairedDepthPath(const QString& colorPath)
{
    const QFileInfo info(colorPath);
    const QString base = info.completeBaseName();
    QString depthBase;
    if (base.startsWith(QStringLiteral("rgb_"), Qt::CaseInsensitive))
    {
        depthBase = QStringLiteral("depth_") + base.mid(4);
    }
    else if (base.startsWith(QStringLiteral("rgb"), Qt::CaseInsensitive))
    {
        depthBase = QStringLiteral("depth") + base.mid(3);
    }
    else
    {
        depthBase = QStringLiteral("depth_") + base;
    }

    const QDir dir = info.dir();
    const QString sameSuffix = dir.filePath(depthBase + QLatin1Char('.') + info.suffix());
    if (QFileInfo::exists(sameSuffix))
    {
        return sameSuffix;
    }
    const QStringList suffixes{
        QStringLiteral("png"), QStringLiteral("tif"), QStringLiteral("tiff"),
        QStringLiteral("jpg"), QStringLiteral("jpeg"), QStringLiteral("bmp"), QStringLiteral("exr")};
    for (const QString& suffix : suffixes)
    {
        const QString candidate = dir.filePath(depthBase + QLatin1Char('.') + suffix);
        if (QFileInfo::exists(candidate))
        {
            return candidate;
        }
    }
    return {};
}

bool RobotDepthColorAlignSession::loadFolder(const QString& folderPath, QString& message)
{
    message.clear();
    QDir dir(folderPath);
    if (!dir.exists())
    {
        message = QStringLiteral("文件夹不存在。");
        return false;
    }

    const QStringList names = dir.entryList(
        {QStringLiteral("*.png"), QStringLiteral("*.jpg"), QStringLiteral("*.jpeg"),
         QStringLiteral("*.bmp"), QStringLiteral("*.tif"), QStringLiteral("*.tiff")},
        QDir::Files,
        QDir::Name);
    std::vector<RobotDepthColorAlignPose> loaded;
    for (const QString& name : names)
    {
        const QString lower = name.toLower();
        if (lower.startsWith(QStringLiteral("depth_")) || lower.startsWith(QStringLiteral("depth.")))
        {
            continue;
        }
        const QString colorPath = dir.filePath(name);
        const QString depthPath = pairedDepthPath(colorPath);
        if (depthPath.isEmpty())
        {
            continue;
        }
        RobotDepthColorAlignPose pose;
        pose.colorPath = colorPath;
        pose.depthPath = depthPath;
        pose.statusText = QStringLiteral("未检测");
        loaded.push_back(pose);
    }
    if (loaded.empty())
    {
        message = QStringLiteral("文件夹中没有成对的彩色图和深度图。命名需为 rgb_* 与 depth_*，或彩色图旁有 depth_ 前缀深度图。");
        return false;
    }

    folderPath_ = folderPath;
    poses_ = std::move(loaded);
    currentIndex_ = 0;
    extrinsics_ = {};
    message = QStringLiteral("已加载 %1 组姿态。").arg(static_cast<int>(poses_.size()));
    return true;
}

bool RobotDepthColorAlignSession::setCurrentIndex(int index)
{
    if (index < 0 || index >= static_cast<int>(poses_.size()))
    {
        return false;
    }
    currentIndex_ = index;
    return true;
}

bool RobotDepthColorAlignSession::loadColorBgr(const QString& path, cv::Mat& bgr, QString& message) const
{
    return RobotColorImageLoader::loadBgrImage(path, bgr, message, nullptr);
}

bool RobotDepthColorAlignSession::loadDepthMillimeters(const QString& path, cv::Mat& depthMm, QString& message) const
{
    cv::Mat depthImage;
    QString loadError;
    if (!loadDepthImageRobust(path, depthImage, loadError))
    {
        message = loadError;
        return false;
    }
    return RobotDepthColorAligner::depthImageToMillimeters(depthImage, depthMmScale_, depthMm, message);
}

bool RobotDepthColorAlignSession::detectCurrentCorners(QString& message)
{
    RobotDepthColorAlignPose* pose = currentPose();
    if (!pose)
    {
        message = QStringLiteral("当前没有姿态组。");
        return false;
    }
    cv::Mat bgr;
    if (!loadColorBgr(pose->colorPath, bgr, message))
    {
        return false;
    }
    cv::Mat annotated;
    pose->cornersDetected = RobotDepthColorAligner::detectBoardCorners(
        bgr, board_, pose->corners, annotated, message);
    pose->colorPlaneReady = false;
    if (!pose->cornersDetected)
    {
        pose->corners.clear();
        pose->statusText = message;
        return false;
    }
    double reprojection = 0.0;
    pose->colorPlaneReady = RobotDepthColorAligner::estimateColorPlane(
        pose->corners, board_, colorIntrinsics_, pose->colorPlane, reprojection, message);
    pose->reprojectionErrorPx = reprojection;
    pose->statusText = pose->colorPlaneReady
        ? QStringLiteral("角点已检出")
        : message;
    extrinsics_ = {};
    return pose->colorPlaneReady;
}

bool RobotDepthColorAlignSession::setCurrentPolygon(
    const std::vector<cv::Point2f>& polygon,
    bool closed,
    QString& message)
{
    RobotDepthColorAlignPose* pose = currentPose();
    if (!pose)
    {
        message = QStringLiteral("当前没有姿态组。");
        return false;
    }
    pose->polygon = polygon;
    pose->polygonClosed = closed && polygon.size() >= 3;
    pose->depthPlaneReady = false;
    pose->depthPointsMm.clear();
    extrinsics_ = {};
    message = pose->polygonClosed
        ? QStringLiteral("板面范围已闭合。")
        : QStringLiteral("板面范围未闭合。");
    return true;
}

bool RobotDepthColorAlignSession::clearCurrentPolygon()
{
    RobotDepthColorAlignPose* pose = currentPose();
    if (!pose)
    {
        return false;
    }
    pose->polygon.clear();
    pose->polygonClosed = false;
    pose->depthPlaneReady = false;
    pose->depthPointsMm.clear();
    extrinsics_ = {};
    return true;
}

bool RobotDepthColorAlignSession::fitCurrentPlanes(QString& message)
{
    RobotDepthColorAlignPose* pose = currentPose();
    if (!pose)
    {
        message = QStringLiteral("当前没有姿态组。");
        return false;
    }
    if (!pose->colorPlaneReady && !detectCurrentCorners(message))
    {
        return false;
    }
    if (!pose->polygonClosed)
    {
        message = QStringLiteral("请先在深度图上圈出并闭合板面内部。");
        return false;
    }

    cv::Mat depthMm;
    if (!loadDepthMillimeters(pose->depthPath, depthMm, message))
    {
        pose->statusText = message;
        return false;
    }
    pose->depthPlaneReady = RobotDepthColorAligner::fitDepthPlane(
        depthMm,
        pose->polygon,
        depthIntrinsics(),
        pose->depthPlane,
        pose->depthPointsMm,
        message);
    pose->statusText = pose->depthPlaneReady
        ? QStringLiteral("两平面已拟合")
        : message;
    extrinsics_ = {};
    return pose->depthPlaneReady;
}

bool RobotDepthColorAlignSession::prepareCurrentPose(QString& message)
{
    RobotDepthColorAlignPose* pose = currentPose();
    if (!pose)
    {
        message = QStringLiteral("当前没有姿态组。");
        return false;
    }
    if (!pose->colorPlaneReady && !detectCurrentCorners(message))
    {
        return false;
    }
    if (!pose->polygonClosed)
    {
        message = QStringLiteral("角点已检出。请在深度图上圈选标定板，右键闭合。");
        pose->statusText = QStringLiteral("待圈选");
        return true;
    }
    if (!pose->depthPlaneReady && !fitCurrentPlanes(message))
    {
        return false;
    }
    message = QStringLiteral("当前组已就绪。");
    return true;
}

void RobotDepthColorAlignSession::invalidateObservations()
{
    for (RobotDepthColorAlignPose& pose : poses_)
    {
        pose.corners.clear();
        pose.cornersDetected = false;
        pose.colorPlaneReady = false;
        pose.depthPlaneReady = false;
        pose.reprojectionErrorPx = 0.0;
        pose.colorPlane = {};
        pose.depthPlane = {};
        pose.depthPointsMm.clear();
        pose.statusText = pose.polygonClosed ? QStringLiteral("待拟合") : QStringLiteral("未检测");
    }
    extrinsics_ = {};
}

int RobotDepthColorAlignSession::readyPoseCount() const
{
    int count = 0;
    for (const RobotDepthColorAlignPose& pose : poses_)
    {
        if (pose.colorPlaneReady && pose.depthPlaneReady)
        {
            ++count;
        }
    }
    return count;
}

bool RobotDepthColorAlignSession::solve(QString& message)
{
    std::vector<RobotDepthColorPoseObservation> observations;
    for (RobotDepthColorAlignPose& pose : poses_)
    {
        if (!pose.colorPlaneReady || !pose.depthPlaneReady)
        {
            const int saved = currentIndex_;
            currentIndex_ = static_cast<int>(&pose - poses_.data());
            QString fitMessage;
            fitCurrentPlanes(fitMessage);
            currentIndex_ = saved;
        }
        if (pose.colorPlaneReady && pose.depthPlaneReady && !pose.depthPointsMm.empty())
        {
            RobotDepthColorPoseObservation observation;
            observation.colorPlane = pose.colorPlane;
            observation.depthPlane = pose.depthPlane;
            observation.depthPointsMm = pose.depthPointsMm;
            observations.push_back(std::move(observation));
        }
    }
    return RobotDepthColorAligner::solveExtrinsics(observations, extrinsics_, message);
}

bool RobotDepthColorAlignSession::alignCurrent(cv::Mat& alignedDepthMm, QString& message)
{
    const RobotDepthColorAlignPose* pose = currentPose();
    if (!pose)
    {
        message = QStringLiteral("当前没有姿态组。");
        return false;
    }
    cv::Mat color;
    if (!loadColorBgr(pose->colorPath, color, message))
    {
        return false;
    }
    cv::Mat depthMm;
    if (!loadDepthMillimeters(pose->depthPath, depthMm, message))
    {
        return false;
    }
    return RobotDepthColorAligner::alignDepthToColor(
        depthMm,
        depthIntrinsics(),
        colorIntrinsics_,
        extrinsics_,
        color.size(),
        alignedDepthMm,
        message);
}

QJsonObject RobotDepthColorAlignSession::toJson() const
{
    QJsonObject root;
    root.insert(QStringLiteral("colorIntrinsics"), intrinsicsToJson(colorIntrinsics_));
    root.insert(QStringLiteral("depthIntrinsics"), intrinsicsToJson(depthIntrinsics()));
    root.insert(QStringLiteral("depthSameAsColor"), depthSameAsColor_);
    QJsonObject board;
    board.insert(QStringLiteral("cols"), board_.cols);
    board.insert(QStringLiteral("rows"), board_.rows);
    board.insert(QStringLiteral("squareSizeMm"), board_.squareSizeMm);
    root.insert(QStringLiteral("board"), board);
    root.insert(QStringLiteral("depthMmScale"), depthMmScale_);
    root.insert(QStringLiteral("folderPath"), folderPath_);
    root.insert(QStringLiteral("currentIndex"), currentIndex_);

    QJsonArray poses;
    for (const RobotDepthColorAlignPose& pose : poses_)
    {
        QJsonObject item;
        item.insert(QStringLiteral("colorPath"), pose.colorPath);
        item.insert(QStringLiteral("depthPath"), pose.depthPath);
        item.insert(QStringLiteral("polygon"), pointsToJson(pose.polygon));
        item.insert(QStringLiteral("polygonClosed"), pose.polygonClosed);
        poses.append(item);
    }
    root.insert(QStringLiteral("poses"), poses);

    QJsonObject extrinsics;
    extrinsics.insert(QStringLiteral("valid"), extrinsics_.valid);
    extrinsics.insert(QStringLiteral("rmsMm"), extrinsics_.rmsMm);
    QJsonArray rotation;
    for (int r = 0; r < 3; ++r)
    {
        QJsonArray row;
        for (int c = 0; c < 3; ++c)
        {
            row.append(extrinsics_.rotation(r, c));
        }
        rotation.append(row);
    }
    extrinsics.insert(QStringLiteral("rotation"), rotation);
    QJsonArray translation;
    translation.append(extrinsics_.translationMm[0]);
    translation.append(extrinsics_.translationMm[1]);
    translation.append(extrinsics_.translationMm[2]);
    extrinsics.insert(QStringLiteral("translationMm"), translation);
    root.insert(QStringLiteral("extrinsics"), extrinsics);
    return root;
}

bool RobotDepthColorAlignSession::fromJson(const QJsonObject& object, QString& message)
{
    message.clear();
    clear();
    colorIntrinsics_ = intrinsicsFromJson(object.value(QStringLiteral("colorIntrinsics")).toObject());
    depthSameAsColor_ = object.value(QStringLiteral("depthSameAsColor")).toBool(true);
    depthIntrinsics_ = intrinsicsFromJson(object.value(QStringLiteral("depthIntrinsics")).toObject());
    syncDepthIntrinsicsFromColor();

    const QJsonObject board = object.value(QStringLiteral("board")).toObject();
    board_.cols = board.value(QStringLiteral("cols")).toInt(board_.cols);
    board_.rows = board.value(QStringLiteral("rows")).toInt(board_.rows);
    board_.squareSizeMm = board.value(QStringLiteral("squareSizeMm")).toDouble(board_.squareSizeMm);
    depthMmScale_ = object.value(QStringLiteral("depthMmScale")).toDouble(1.0);
    folderPath_ = object.value(QStringLiteral("folderPath")).toString();

    for (const QJsonValue& value : object.value(QStringLiteral("poses")).toArray())
    {
        const QJsonObject item = value.toObject();
        RobotDepthColorAlignPose pose;
        pose.colorPath = item.value(QStringLiteral("colorPath")).toString();
        pose.depthPath = item.value(QStringLiteral("depthPath")).toString();
        pose.polygon = pointsFromJson(item.value(QStringLiteral("polygon")).toArray());
        pose.polygonClosed = item.value(QStringLiteral("polygonClosed")).toBool(false) && pose.polygon.size() >= 3;
        pose.statusText = QStringLiteral("已恢复");
        if (!pose.colorPath.isEmpty() && !pose.depthPath.isEmpty())
        {
            poses_.push_back(pose);
        }
    }
    currentIndex_ = poses_.empty()
        ? -1
        : qBound(0, object.value(QStringLiteral("currentIndex")).toInt(0), static_cast<int>(poses_.size()) - 1);

    const QJsonObject extrinsics = object.value(QStringLiteral("extrinsics")).toObject();
    extrinsics_.valid = extrinsics.value(QStringLiteral("valid")).toBool(false);
    extrinsics_.rmsMm = extrinsics.value(QStringLiteral("rmsMm")).toDouble(0.0);
    const QJsonArray rotation = extrinsics.value(QStringLiteral("rotation")).toArray();
    if (rotation.size() == 3)
    {
        for (int r = 0; r < 3; ++r)
        {
            const QJsonArray row = rotation.at(r).toArray();
            for (int c = 0; c < 3 && c < row.size(); ++c)
            {
                extrinsics_.rotation(r, c) = row.at(c).toDouble();
            }
        }
    }
    const QJsonArray translation = extrinsics.value(QStringLiteral("translationMm")).toArray();
    if (translation.size() == 3)
    {
        extrinsics_.translationMm = cv::Vec3d(
            translation.at(0).toDouble(),
            translation.at(1).toDouble(),
            translation.at(2).toDouble());
    }
    message = QStringLiteral("对齐会话已读入。");
    return true;
}

QString RobotDepthColorAlignSession::settingsFilePath()
{
    return QDir(RobotCalibrationSettingsStore::settingsDirectory())
        .filePath(QStringLiteral("depth_color_align.json"));
}

bool RobotDepthColorAlignSession::saveSettings(QString& message) const
{
    if (!RobotCalibrationSettingsStore::ensureDirectoryExists())
    {
        message = QStringLiteral("无法创建标定设置目录。");
        return false;
    }
    QFile file(settingsFilePath());
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        message = QStringLiteral("无法写入深度对齐设置。");
        return false;
    }
    file.write(QJsonDocument(toJson()).toJson(QJsonDocument::Indented));
    message = QStringLiteral("深度对齐设置已保存。");
    return true;
}

bool RobotDepthColorAlignSession::loadSettings(QString& message)
{
    QFile file(settingsFilePath());
    if (!file.exists())
    {
        message = QStringLiteral("还没有深度对齐设置。");
        return false;
    }
    if (!file.open(QIODevice::ReadOnly))
    {
        message = QStringLiteral("无法读取深度对齐设置。");
        return false;
    }
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
    if (!document.isObject())
    {
        message = QStringLiteral("深度对齐设置格式无效。");
        return false;
    }
    return fromJson(document.object(), message);
}

void RobotDepthColorAlignSession::syncDepthIntrinsicsFromColor()
{
    if (depthSameAsColor_)
    {
        depthIntrinsics_ = colorIntrinsics_;
    }
}

RobotDepthColorAlignPose* RobotDepthColorAlignSession::currentPose()
{
    if (currentIndex_ < 0 || currentIndex_ >= static_cast<int>(poses_.size()))
    {
        return nullptr;
    }
    return &poses_[static_cast<size_t>(currentIndex_)];
}

const RobotDepthColorAlignPose* RobotDepthColorAlignSession::currentPose() const
{
    if (currentIndex_ < 0 || currentIndex_ >= static_cast<int>(poses_.size()))
    {
        return nullptr;
    }
    return &poses_[static_cast<size_t>(currentIndex_)];
}
