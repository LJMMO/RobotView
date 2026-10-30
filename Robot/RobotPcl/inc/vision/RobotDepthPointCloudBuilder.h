#ifndef _ROBOTPCL_DEPTH_POINT_CLOUD_BUILDER_H_
#define _ROBOTPCL_DEPTH_POINT_CLOUD_BUILDER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"
#include "vision/RobotDepthImageInfo.h"
#include "vision/RobotPclIntrinsics.h"

#include <opencv2/core.hpp>

#include <QString>
#include <vector>

class ROBOTPCL_API RobotDepthPointCloudBuilder
{
public:
    struct Options
    {
        double depthScale = 0.001;
        double minDepthMeters = 0.01;
        double maxDepthMeters = 500.0;
        int pixelStride = 1;
        bool autoAdjustDepthUnit = true;
        double* resolvedDepthScale = nullptr;
    };

    static bool loadDepthImage(
        const QString& filePath,
        cv::Mat& depthImage,
        QString& errorMessage,
        QString* loadNote = nullptr,
        QString* fileFormat = nullptr);

    static bool analyzeDepthImage(const cv::Mat& depthImage, RobotDepthImageInfo& info);

    static bool analyzeDepthImageFile(
        const QString& filePath,
        RobotDepthImageInfo& info,
        cv::Mat* depthImage = nullptr);

    // 将深度图转为伪彩色 BGR，便于在界面上预览。
    static cv::Mat depthToDisplayBgr(const cv::Mat& depthImage);

    // 在深度图伪彩色上叠加若干 mask（与点云反投影使用同一像素坐标）。
    static bool renderDepthWithMaskOverlay(
        const cv::Mat& depthImage,
        const std::vector<cv::Mat>& masks,
        cv::Mat& annotatedBgr,
        QString& errorMessage);

    // 针孔模型反投影：X=(u-cx)*Z/fx, Y=(v-cy)*Z/fy, Z=raw*depthScale（输出坐标为毫米）。
    static bool buildFromDepth(
        const cv::Mat& depthImage,
        const RobotPclIntrinsics& intrinsics,
        const Options& options,
        RobotColoredPointCloud& cloud,
        QString& errorMessage);

    static bool buildFromDepthFile(
        const QString& filePath,
        const RobotPclIntrinsics& intrinsics,
        const Options& options,
        RobotColoredPointCloud& cloud,
        QString& errorMessage);

    static bool buildFromDepthAndMask(
        const cv::Mat& depthImage,
        const cv::Mat& featureMask,
        const RobotPclIntrinsics& intrinsics,
        const Options& options,
        RobotColoredPointCloud& cloud,
        QString& errorMessage);

    /// 仅反投影掩膜内特征像素（全红点），用于特征块。
    static bool buildFeatureOnlyFromDepthAndMask(
        const cv::Mat& depthImage,
        const cv::Mat& featureMask,
        const RobotPclIntrinsics& intrinsics,
        const Options& options,
        RobotColoredPointCloud& cloud,
        QString& errorMessage);
};

#endif // _ROBOTPCL_DEPTH_POINT_CLOUD_BUILDER_H_
