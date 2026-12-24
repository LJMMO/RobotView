#ifndef _ROBOTCAMERACALIBRATION_DEPTH_COLOR_ALIGN_SESSION_H_
#define _ROBOTCAMERACALIBRATION_DEPTH_COLOR_ALIGN_SESSION_H_
#include "RobotExport.h"

#include "calibration/RobotDepthColorAligner.h"
#include "core/RobotTypes.h"
#include "vision/RobotCameraModel.h"

#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <vector>

struct ROBOTCAMERACALIBRATION_API RobotDepthColorAlignPose
{
    QString colorPath;
    QString depthPath;
    std::vector<cv::Point2f> corners;
    std::vector<cv::Point2f> polygon;
    bool polygonClosed = false;
    bool cornersDetected = false;
    bool colorPlaneReady = false;
    bool depthPlaneReady = false;
    double reprojectionErrorPx = 0.0;
    RobotDepthColorPlane colorPlane;
    RobotDepthColorPlane depthPlane;
    std::vector<cv::Point3d> depthPointsMm;
    QString statusText;
};

class ROBOTCAMERACALIBRATION_API RobotDepthColorAlignSession
{
public:
    void setColorIntrinsics(const RobotCameraIntrinsics& intrinsics);
    void setDepthIntrinsics(const RobotCameraIntrinsics& intrinsics);
    void setDepthSameAsColor(bool same);
    void setBoardParams(const BoardParams& board);
    void setDepthMmScale(double scale);
    void setFolderPath(const QString& folderPath);

    RobotCameraIntrinsics colorIntrinsics() const;
    RobotCameraIntrinsics depthIntrinsics() const;
    bool depthSameAsColor() const;
    BoardParams boardParams() const;
    double depthMmScale() const;
    QString folderPath() const;
    const std::vector<RobotDepthColorAlignPose>& poses() const;
    int currentIndex() const;
    RobotDepthColorExtrinsics extrinsics() const;

    void clear();
    bool addPose(const QString& colorPath, const QString& depthPath, QString& message);
    bool loadFolder(const QString& folderPath, QString& message);
    bool setCurrentIndex(int index);
    bool detectCurrentCorners(QString& message);
    bool setCurrentPolygon(const std::vector<cv::Point2f>& polygon, bool closed, QString& message);
    bool clearCurrentPolygon();
    bool fitCurrentPlanes(QString& message);
    bool prepareCurrentPose(QString& message);
    void invalidateObservations();
    int readyPoseCount() const;
    bool solve(QString& message);
    bool alignCurrent(cv::Mat& alignedDepthMm, QString& message);

    bool loadColorBgr(const QString& path, cv::Mat& bgr, QString& message) const;
    bool loadDepthMillimeters(const QString& path, cv::Mat& depthMm, QString& message) const;

    QJsonObject toJson() const;
    bool fromJson(const QJsonObject& object, QString& message);

    static QString settingsFilePath();
    bool saveSettings(QString& message) const;
    bool loadSettings(QString& message);

    static QString pairedDepthPath(const QString& colorPath);

private:
    void syncDepthIntrinsicsFromColor();
    RobotDepthColorAlignPose* currentPose();
    const RobotDepthColorAlignPose* currentPose() const;

    RobotCameraIntrinsics colorIntrinsics_;
    RobotCameraIntrinsics depthIntrinsics_;
    bool depthSameAsColor_ = true;
    BoardParams board_;
    double depthMmScale_ = 1.0;
    QString folderPath_;
    std::vector<RobotDepthColorAlignPose> poses_;
    int currentIndex_ = -1;
    RobotDepthColorExtrinsics extrinsics_;
};

#endif // _ROBOTCAMERACALIBRATION_DEPTH_COLOR_ALIGN_SESSION_H_
