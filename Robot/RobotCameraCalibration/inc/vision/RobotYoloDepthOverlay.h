#ifndef _ROBOTCAMERACALIBRATION_YOLO_DEPTH_OVERLAY_H_
#define _ROBOTCAMERACALIBRATION_YOLO_DEPTH_OVERLAY_H_
#include "RobotExport.h"

#include "vision/RobotYoloSegTypes.h"

#include <opencv2/core.hpp>

#include <QString>

class ROBOTCAMERACALIBRATION_API RobotYoloDepthOverlay
{
public:
    static cv::Mat buildFeatureMask(const RobotYoloSegResult& result, const cv::Size& imageSize);
    static cv::Mat buildDetectionMask(const RobotYoloSegDetection& detection, const cv::Size& imageSize);

    static bool renderDepthWithSegOverlay(
        const cv::Mat& depthImage,
        const std::vector<RobotYoloSegDetection>& detections,
        cv::Mat& annotatedBgr,
        QString& errorMessage);
};

#endif // _ROBOTCAMERACALIBRATION_YOLO_DEPTH_OVERLAY_H_
