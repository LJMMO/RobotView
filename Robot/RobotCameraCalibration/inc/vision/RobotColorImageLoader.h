#ifndef _ROBOTCAMERACALIBRATION_COLOR_IMAGE_LOADER_H_
#define _ROBOTCAMERACALIBRATION_COLOR_IMAGE_LOADER_H_
#include "RobotExport.h"

#include <opencv2/core.hpp>

#include <QString>

#include <vector>

class QImage;

struct ROBOTCAMERACALIBRATION_API RobotBgrTextLabel
{
    QString text;
    int x = 0;
    int y = 0;
    cv::Scalar bgrColor;
};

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

    /// OpenCV putText 不支持中文；在 BGR 图上用 Qt 绘制 UTF-8 标签（原地覆盖）。
    static void drawUtf8LabelsOnBgr(cv::Mat& bgrImage, const std::vector<RobotBgrTextLabel>& labels);
};

#endif // _ROBOTCAMERACALIBRATION_COLOR_IMAGE_LOADER_H_
