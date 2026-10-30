#ifndef _ROBOTCAMERACALIBRATION_YOLO_SEG_TYPES_H_
#define _ROBOTCAMERACALIBRATION_YOLO_SEG_TYPES_H_
#include "RobotExport.h"

#include <opencv2/core.hpp>

#include <QString>
#include <vector>

struct ROBOTCAMERACALIBRATION_API RobotYoloSegParams
{
    float confThreshold = 0.25f;
    float iouThreshold = 0.45f;
    int inputWidth = 640;
    int inputHeight = 640;
};

struct ROBOTCAMERACALIBRATION_API RobotYoloSegDetection
{
    int classId = -1;
    QString className;
    float confidence = 0.0f;
    cv::Rect box;
    cv::Mat mask;
};

struct ROBOTCAMERACALIBRATION_API RobotYoloSegResult
{
    std::vector<RobotYoloSegDetection> detections;
    cv::Mat annotatedBgr;
    bool success = false;
    QString errorMessage;
};

#endif // _ROBOTCAMERACALIBRATION_YOLO_SEG_TYPES_H_
