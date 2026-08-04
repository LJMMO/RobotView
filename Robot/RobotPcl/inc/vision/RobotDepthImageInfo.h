#ifndef _ROBOTPCL_DEPTH_IMAGE_INFO_H_
#define _ROBOTPCL_DEPTH_IMAGE_INFO_H_
#include "RobotExport.h"

#include <QString>

struct ROBOTPCL_API RobotDepthImageInfo
{
    bool valid = false;
    QString errorMessage;
    int width = 0;
    int height = 0;
    int channels = 1;
    QString fileFormat;
    QString loadNote;
    int validPixelCount = 0;
    int sampledPixelCount = 0;
    double rawMin = 0.0;
    double rawMax = 0.0;
    double rawMedian = 0.0;
    double suggestedDepthScale = 0.001;
    QString likelyUnit;
    QString usageHint;
};

#endif // _ROBOTPCL_DEPTH_IMAGE_INFO_H_
