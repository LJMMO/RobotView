#ifndef _ROBOTCAMERACALIBRATION_DEPTH_COLOR_ALIGNER_H_
#define _ROBOTCAMERACALIBRATION_DEPTH_COLOR_ALIGNER_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "vision/RobotCameraModel.h"

#include <opencv2/core.hpp>

#include <QString>
#include <vector>

struct ROBOTCAMERACALIBRATION_API RobotDepthColorPlane
{
    double nx = 0.0;
    double ny = 0.0;
    double nz = -1.0;
    double d = 0.0;
    bool valid = false;
};

struct ROBOTCAMERACALIBRATION_API RobotDepthColorPoseObservation
{
    RobotDepthColorPlane colorPlane;
    RobotDepthColorPlane depthPlane;
    std::vector<cv::Point3d> depthPointsMm;
};

struct ROBOTCAMERACALIBRATION_API RobotDepthColorExtrinsics
{
    cv::Matx33d rotation = cv::Matx33d::eye();
    cv::Vec3d translationMm = cv::Vec3d(0.0, 0.0, 0.0);
    double rmsMm = 0.0;
    bool valid = false;
};

class ROBOTCAMERACALIBRATION_API RobotDepthColorAligner
{
public:
    static cv::Mat cameraMatrix(const RobotCameraIntrinsics& intrinsics);
    static cv::Mat distortionCoeffs(const RobotCameraIntrinsics& intrinsics);

    static bool detectBoardCorners(
        const cv::Mat& bgrImage,
        const BoardParams& board,
        std::vector<cv::Point2f>& corners,
        cv::Mat& annotatedBgr,
        QString& message);

    static bool estimateColorPlane(
        const std::vector<cv::Point2f>& corners,
        const BoardParams& board,
        const RobotCameraIntrinsics& colorIntrinsics,
        RobotDepthColorPlane& plane,
        double& reprojectionErrorPx,
        QString& message);

    static bool depthImageToMillimeters(
        const cv::Mat& depthImage,
        double depthMmScale,
        cv::Mat& depthMm,
        QString& message);

    static bool fitDepthPlane(
        const cv::Mat& depthMm,
        const std::vector<cv::Point2f>& polygon,
        const RobotCameraIntrinsics& depthIntrinsics,
        RobotDepthColorPlane& plane,
        std::vector<cv::Point3d>& inlierPointsMm,
        QString& message);

    static bool solveExtrinsics(
        const std::vector<RobotDepthColorPoseObservation>& observations,
        RobotDepthColorExtrinsics& extrinsics,
        QString& message);

    static bool alignDepthToColor(
        const cv::Mat& depthMm,
        const RobotCameraIntrinsics& depthIntrinsics,
        const RobotCameraIntrinsics& colorIntrinsics,
        const RobotDepthColorExtrinsics& extrinsics,
        const cv::Size& colorSize,
        cv::Mat& alignedDepthMm,
        QString& message);

    static cv::Mat renderDepthEdgesOnColor(
        const cv::Mat& colorBgr,
        const cv::Mat& depthMm);
};

#endif // _ROBOTCAMERACALIBRATION_DEPTH_COLOR_ALIGNER_H_
