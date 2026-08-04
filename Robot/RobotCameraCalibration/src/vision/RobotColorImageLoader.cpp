#include "vision/RobotColorImageLoader.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <QFile>
#include <QFileInfo>
#include <QImage>

namespace
{
    cv::Mat decodeImageFile(const QString& filePath)
    {
        QFile file(filePath);
        if (file.open(QIODevice::ReadOnly))
        {
            const QByteArray bytes = file.readAll();
            if (!bytes.isEmpty())
            {
                std::vector<uchar> buffer(bytes.begin(), bytes.end());
                cv::Mat decoded = cv::imdecode(buffer, cv::IMREAD_UNCHANGED);
                if (!decoded.empty())
                {
                    return decoded;
                }
            }
        }

        return cv::imread(filePath.toLocal8Bit().constData(), cv::IMREAD_UNCHANGED);
    }

    QString channelDescription(int channels)
    {
        switch (channels)
        {
        case 1:
            return QStringLiteral("单通道灰度");
        case 3:
            return QStringLiteral("三通道彩色");
        case 4:
            return QStringLiteral("四通道(含 Alpha)");
        default:
            return QStringLiteral("%1 通道").arg(channels);
        }
    }
}

QString RobotColorImageLoader::openFileDialogFilter()
{
    return QStringLiteral(
        "图像 (*.png *.jpg *.jpeg *.bmp *.tif *.tiff *.webp *.gif *.pgm *.ppm);;"
        "JPEG (*.jpg *.jpeg);;"
        "PNG (*.png);;"
        "TIFF (*.tif *.tiff);;"
        "WebP (*.webp);;"
        "所有文件 (*.*)");
}

bool RobotColorImageLoader::loadBgrImage(
    const QString& filePath,
    cv::Mat& bgrImage,
    QString& errorMessage,
    RobotColorImageInfo* info)
{
    errorMessage.clear();
    bgrImage.release();
    if (info)
    {
        *info = RobotColorImageInfo();
    }

    if (filePath.isEmpty())
    {
        errorMessage = QStringLiteral("图像路径为空");
        return false;
    }

    const cv::Mat loaded = decodeImageFile(filePath);
    if (loaded.empty())
    {
        errorMessage = QStringLiteral("无法读取图像: %1").arg(filePath);
        return false;
    }

    if (info)
    {
        info->width = loaded.cols;
        info->height = loaded.rows;
        info->sourceChannels = loaded.channels();
        info->formatHint = channelDescription(loaded.channels());
    }

    switch (loaded.channels())
    {
    case 1:
        cv::cvtColor(loaded, bgrImage, cv::COLOR_GRAY2BGR);
        if (info)
        {
            info->loadNote = QStringLiteral("灰度图已自动转为三通道供 YOLO 推理");
        }
        break;
    case 3:
        bgrImage = loaded;
        if (info)
        {
            info->loadNote = QStringLiteral("已按 BGR 三通道彩色图加载");
        }
        break;
    case 4:
        cv::cvtColor(loaded, bgrImage, cv::COLOR_BGRA2BGR);
        if (info)
        {
            info->loadNote = QStringLiteral("含透明通道，已忽略 Alpha 并转为 BGR");
        }
        break;
    default:
        errorMessage = QStringLiteral("不支持的图像通道数: %1").arg(loaded.channels());
        return false;
    }

    const QString suffix = QFileInfo(filePath).suffix().toLower();
    if (suffix == QLatin1String("jpg") || suffix == QLatin1String("jpeg"))
    {
        if (info && !info->loadNote.isEmpty())
        {
            info->loadNote += QStringLiteral("；JPEG 为有损压缩格式");
        }
    }

    return !bgrImage.empty();
}

QImage RobotColorImageLoader::toQImage(const cv::Mat& bgrImage)
{
    if (bgrImage.empty())
    {
        return {};
    }

    cv::Mat rgb;
    cv::cvtColor(bgrImage, rgb, cv::COLOR_BGR2RGB);
    return QImage(
        rgb.data,
        rgb.cols,
        rgb.rows,
        static_cast<int>(rgb.step),
        QImage::Format_RGB888).copy();
}
