#ifndef _ROBOTCAMERACALIBRATION_COLOR_IMAGE_LOADER_H_
#define _ROBOTCAMERACALIBRATION_COLOR_IMAGE_LOADER_H_
#include "RobotExport.h"

#include <opencv2/core.hpp>

#include <QString>

class QImage;

struct ROBOTCAMERACALIBRATION_API RobotColorImageInfo
{
    int width = 0;
    int height = 0;
    int sourceChannels = 0;
    QString formatHint;
    QString loadNote;
};

class ROBOTCAMERACALIBRATION_API RobotColorImageLoader
{
public:
    static QString openFileDialogFilter();

    static bool loadBgrImage(
        const QString& filePath,
        cv::Mat& bgrImage,
        QString& errorMessage,
        RobotColorImageInfo* info = nullptr);

    static QImage toQImage(const cv::Mat& bgrImage);
};

#endif // _ROBOTCAMERACALIBRATION_COLOR_IMAGE_LOADER_H_
