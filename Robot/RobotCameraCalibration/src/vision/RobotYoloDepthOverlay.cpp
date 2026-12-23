#include "vision/RobotYoloDepthOverlay.h"

#include "vision/RobotColorImageLoader.h"
#include "vision/RobotDepthPointCloudBuilder.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>

namespace
{
    cv::Scalar segColorForClass(int classId)
    {
        static const cv::Scalar palette[] = {
            {0, 255, 255},
            {255, 0, 255},
            {0, 255, 128},
            {255, 128, 0},
            {128, 0, 255},
            {0, 128, 255},
            {255, 0, 128},
            {128, 255, 0},
        };
        return palette[classId % (sizeof(palette) / sizeof(palette[0]))];
    }
}

cv::Mat RobotYoloDepthOverlay::buildFeatureMask(
    const RobotYoloSegResult& result,
    const cv::Size& imageSize)
{
    cv::Mat featureMask = cv::Mat::zeros(imageSize, CV_8UC1);
    for (const RobotYoloSegDetection& detection : result.detections)
    {
        const cv::Mat resizedMask = buildDetectionMask(detection, imageSize);
        if (resizedMask.empty())
        {
            continue;
        }
        cv::bitwise_or(featureMask, resizedMask, featureMask);
    }

    return featureMask;
}

cv::Mat RobotYoloDepthOverlay::buildDetectionMask(
    const RobotYoloSegDetection& detection,
    const cv::Size& imageSize)
{
    if (detection.mask.empty() || imageSize.width <= 0 || imageSize.height <= 0)
    {
        return cv::Mat();
    }

    cv::Mat resizedMask;
    if (detection.mask.size() != imageSize)
    {
        cv::resize(detection.mask, resizedMask, imageSize, 0.0, 0.0, cv::INTER_NEAREST);
    }
    else
    {
        resizedMask = detection.mask;
    }
    return resizedMask;
}

bool RobotYoloDepthOverlay::renderDepthWithSegOverlay(
    const cv::Mat& depthImage,
    const std::vector<RobotYoloSegDetection>& detections,
    cv::Mat& annotatedBgr,
    QString& errorMessage)
{
    errorMessage.clear();
    annotatedBgr.release();

    if (depthImage.empty())
    {
        errorMessage = QStringLiteral("深度图为空");
        return false;
    }

    const cv::Mat depthBgr = RobotDepthPointCloudBuilder::depthToDisplayBgr(depthImage);
    if (depthBgr.empty())
    {
        errorMessage = QStringLiteral("无法生成深度图预览");
        return false;
    }

    cv::Mat annotated = depthBgr.clone();
    cv::Mat overlay = cv::Mat::zeros(depthBgr.size(), CV_8UC3);
    std::vector<RobotBgrTextLabel> textLabels;
    textLabels.reserve(detections.size());

    for (const RobotYoloSegDetection& detection : detections)
    {
        if (detection.mask.empty())
        {
            continue;
        }

        cv::Mat resizedMask;
        if (detection.mask.size() != depthBgr.size())
        {
            cv::resize(detection.mask, resizedMask, depthBgr.size(), 0.0, 0.0, cv::INTER_NEAREST);
        }
        else
        {
            resizedMask = detection.mask;
        }

        const cv::Scalar color = segColorForClass(detection.classId);
        overlay.setTo(color, resizedMask);

        if (detection.box.width > 0 && detection.box.height > 0)
        {
            cv::rectangle(annotated, detection.box, color, 2);
            RobotBgrTextLabel textLabel;
            textLabel.text = detection.className + QStringLiteral(" ") +
                QString::number(detection.confidence, 'f', 2);
            textLabel.x = detection.box.x;
            textLabel.y = std::max(0, detection.box.y - 5);
            textLabel.bgrColor = color;
            textLabels.push_back(std::move(textLabel));
        }
    }

    cv::addWeighted(annotated, 0.65, overlay, 0.35, 0.0, annotatedBgr);
    RobotColorImageLoader::drawUtf8LabelsOnBgr(annotatedBgr, textLabels);
    return !annotatedBgr.empty();
}
