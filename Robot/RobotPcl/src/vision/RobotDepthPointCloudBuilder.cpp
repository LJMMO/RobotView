#include "vision/RobotDepthPointCloudBuilder.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <QFileInfo>

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{
    double readRawDepth(const cv::Mat& depthImage, int row, int col)
    {
        switch (depthImage.type())
        {
        case CV_8UC1:
            return static_cast<double>(depthImage.at<uint8_t>(row, col));
        case CV_16UC1:
            return static_cast<double>(depthImage.at<uint16_t>(row, col));
        case CV_32FC1:
            return static_cast<double>(depthImage.at<float>(row, col));
        default:
            return 0.0;
        }
    }

    bool isInvalidRawDepth(double rawDepth, int depthType)
    {
        if (!std::isfinite(rawDepth) || rawDepth <= 0.0)
        {
            return true;
        }

        if (depthType == CV_16UC1 && rawDepth >= 65535.0)
        {
            return true;
        }

        return false;
    }

    bool isDepthInRange(double depthMeters, double minDepthMeters, double maxDepthMeters)
    {
        return std::isfinite(depthMeters) &&
            depthMeters >= minDepthMeters &&
            depthMeters <= maxDepthMeters;
    }

    bool isFeaturePixel(const cv::Mat& featureMask, int row, int col)
    {
        if (featureMask.empty() || featureMask.type() != CV_8UC1)
        {
            return false;
        }

        return featureMask.at<uint8_t>(row, col) > 0;
    }

    struct RawDepthStats
    {
        int sampleCount = 0;
        double minPositive = 0.0;
        double maxPositive = 0.0;
        double medianPositive = 0.0;
    };

    RawDepthStats collectRawDepthStats(const cv::Mat& depthImage, int stride)
    {
        RawDepthStats stats;
        std::vector<double> samples;
        samples.reserve(static_cast<size_t>((depthImage.rows / stride + 1) * (depthImage.cols / stride + 1)));

        const int rows = depthImage.rows;
        const int cols = depthImage.cols;
        for (int row = 0; row < rows; row += stride)
        {
            for (int col = 0; col < cols; col += stride)
            {
                const double rawDepth = readRawDepth(depthImage, row, col);
                if (isInvalidRawDepth(rawDepth, depthImage.type()))
                {
                    continue;
                }

                samples.push_back(rawDepth);
            }
        }

        stats.sampleCount = static_cast<int>(samples.size());
        if (samples.empty())
        {
            return stats;
        }

        std::sort(samples.begin(), samples.end());
        stats.minPositive = samples.front();
        stats.maxPositive = samples.back();
        stats.medianPositive = samples[samples.size() / 2];
        return stats;
    }

    int countValidDepthPixels(
        const cv::Mat& depthImage,
        double depthScale,
        double minDepthMeters,
        double maxDepthMeters,
        int stride)
    {
        int validCount = 0;
        const int rows = depthImage.rows;
        const int cols = depthImage.cols;
        for (int row = 0; row < rows; row += stride)
        {
            for (int col = 0; col < cols; col += stride)
            {
                const double rawDepth = readRawDepth(depthImage, row, col);
                if (isInvalidRawDepth(rawDepth, depthImage.type()))
                {
                    continue;
                }

                const double depthMeters = rawDepth * depthScale;
                if (isDepthInRange(depthMeters, minDepthMeters, maxDepthMeters))
                {
                    ++validCount;
                }
            }
        }
        return validCount;
    }

    std::vector<double> candidateDepthScales(const cv::Mat& depthImage, double userScale)
    {
        std::vector<double> candidates;
        auto appendUnique = [&candidates](double value) {
            if (value <= 0.0 || !std::isfinite(value))
            {
                return;
            }

            const auto found = std::find_if(
                candidates.begin(),
                candidates.end(),
                [value](double existing) {
                    return std::abs(existing - value) <= existing * 1e-6;
                });
            if (found == candidates.end())
            {
                candidates.push_back(value);
            }
        };

        appendUnique(userScale);
        if (depthImage.type() == CV_32FC1)
        {
            appendUnique(1.0);
            appendUnique(0.001);
            appendUnique(0.01);
        }
        else
        {
            appendUnique(0.001);
            appendUnique(0.01);
            appendUnique(1.0);
            appendUnique(0.0001);
        }
        return candidates;
    }

    double chooseDepthScale(
        const cv::Mat& depthImage,
        const RobotDepthPointCloudBuilder::Options& options,
        int stride)
    {
        const RawDepthStats stats = collectRawDepthStats(depthImage, stride);
        if (stats.sampleCount == 0)
        {
            return options.depthScale;
        }

        const std::vector<double> candidates = candidateDepthScales(depthImage, options.depthScale);
        double bestScale = options.depthScale;
        int bestCount = -1;

        const double searchMinDepth = 0.001;
        const double searchMaxDepth = 200.0;
        for (double candidateScale : candidates)
        {
            const int validCount = countValidDepthPixels(
                depthImage,
                candidateScale,
                searchMinDepth,
                searchMaxDepth,
                stride);
            if (validCount > bestCount)
            {
                bestCount = validCount;
                bestScale = candidateScale;
            }
        }

        return bestScale;
    }

    std::pair<double, double> chooseDepthRange(
        const cv::Mat& depthImage,
        double depthScale,
        int stride)
    {
        std::vector<double> scaledDepths;
        scaledDepths.reserve(static_cast<size_t>((depthImage.rows / stride + 1) * (depthImage.cols / stride + 1)));

        const int rows = depthImage.rows;
        const int cols = depthImage.cols;
        for (int row = 0; row < rows; row += stride)
        {
            for (int col = 0; col < cols; col += stride)
            {
                const double rawDepth = readRawDepth(depthImage, row, col);
                if (isInvalidRawDepth(rawDepth, depthImage.type()))
                {
                    continue;
                }

                const double depthMeters = rawDepth * depthScale;
                if (std::isfinite(depthMeters) && depthMeters > 0.0)
                {
                    scaledDepths.push_back(depthMeters);
                }
            }
        }

        if (scaledDepths.empty())
        {
            return {0.01, 10.0};
        }

        std::sort(scaledDepths.begin(), scaledDepths.end());
        const double minDepth = scaledDepths.front();
        const double maxDepth = scaledDepths.back();
        const size_t lowIndex = scaledDepths.size() / 100;
        const size_t highIndex = scaledDepths.size() - 1 - lowIndex;
        const double pLow = scaledDepths[lowIndex];
        const double pHigh = scaledDepths[highIndex];

        const double minDepthMeters = std::max(0.001, std::min(pLow, minDepth) * 0.8);
        const double maxDepthMeters = std::min(500.0, std::max(pHigh, maxDepth) * 1.2);
        if (maxDepthMeters <= minDepthMeters)
        {
            return {0.01, std::max(10.0, maxDepth * 1.2)};
        }
        return {minDepthMeters, maxDepthMeters};
    }

    bool buildPointCloudInternal(
        const cv::Mat& depthImage,
        const cv::Mat& featureMask,
        const RobotPclIntrinsics& intrinsics,
        double depthScale,
        double minDepthMeters,
        double maxDepthMeters,
        int stride,
        bool colorizeByMask,
        bool featurePixelsOnly,
        RobotColoredPointCloud& cloud)
    {
        cloud.clear();

        const int rows = depthImage.rows;
        const int cols = depthImage.cols;
        cloud.reserve((rows / stride) * (cols / stride));

        const double fx = intrinsics.fx;
        const double fy = intrinsics.fy;
        const double cx = intrinsics.cx;
        const double cy = intrinsics.cy;

        for (int row = 0; row < rows; row += stride)
        {
            for (int col = 0; col < cols; col += stride)
            {
                const bool isFeature = isFeaturePixel(featureMask, row, col);
                if (featurePixelsOnly && !isFeature)
                {
                    continue;
                }

                const double rawDepth = readRawDepth(depthImage, row, col);
                if (isInvalidRawDepth(rawDepth, depthImage.type()))
                {
                    continue;
                }

                // Z（米）= raw × depthScale；16 位毫米深度 depthScale=0.001
                const double depthMeters = rawDepth * depthScale;
                if (!isDepthInRange(depthMeters, minDepthMeters, maxDepthMeters))
                {
                    continue;
                }

                // 存储为毫米，与 CAD 和视口一致。深度筛选仍用米，避免改动范围参数。
                constexpr double kMillimetersPerMeter = 1000.0;
                const double x = (static_cast<double>(col) - cx) * depthMeters / fx * kMillimetersPerMeter;
                const double y = (static_cast<double>(row) - cy) * depthMeters / fy * kMillimetersPerMeter;
                const double z = depthMeters * kMillimetersPerMeter;

                std::uint8_t r = 200;
                std::uint8_t g = 200;
                std::uint8_t b = 200;
                if (colorizeByMask || featurePixelsOnly)
                {
                    if (isFeature)
                    {
                        r = 255;
                        g = 0;
                        b = 0;
                    }
                    else
                    {
                        r = 0;
                        g = 255;
                        b = 0;
                    }
                }

                cloud.addPoint(
                    static_cast<float>(x),
                    static_cast<float>(y),
                    static_cast<float>(z),
                    r,
                    g,
                    b);
            }
        }

        return !cloud.empty();
    }

    void resolveBackprojectParameters(
        const cv::Mat& depthImage,
        const RobotDepthPointCloudBuilder::Options& options,
        int stride,
        double& depthScale,
        double& minDepthMeters,
        double& maxDepthMeters)
    {
        depthScale = options.depthScale;
        minDepthMeters = options.minDepthMeters;
        maxDepthMeters = options.maxDepthMeters;

        if (!options.autoAdjustDepthUnit)
        {
            const RawDepthStats stats = collectRawDepthStats(depthImage, stride);
            if (stats.sampleCount > 0)
            {
                const double dataMaxMeters = stats.maxPositive * depthScale * 1.05;
                if (dataMaxMeters > maxDepthMeters)
                {
                    maxDepthMeters = dataMaxMeters;
                }
            }
            return;
        }

        depthScale = chooseDepthScale(depthImage, options, stride);
        const auto depthRange = chooseDepthRange(depthImage, depthScale, stride);
        minDepthMeters = depthRange.first;
        maxDepthMeters = depthRange.second;
    }

    bool buildPointCloudInternal(
        const cv::Mat& depthImage,
        const cv::Mat& featureMask,
        const RobotPclIntrinsics& intrinsics,
        double depthScale,
        double minDepthMeters,
        double maxDepthMeters,
        int stride,
        RobotColoredPointCloud& cloud)
    {
        return buildPointCloudInternal(
            depthImage,
            featureMask,
            intrinsics,
            depthScale,
            minDepthMeters,
            maxDepthMeters,
            stride,
            true,
            false,
            cloud);
    }

    QString depthTypeLabel(int depthType)
    {
        switch (depthType)
        {
        case CV_8UC1:
            return QStringLiteral("8UC1");
        case CV_16UC1:
            return QStringLiteral("16UC1");
        case CV_32FC1:
            return QStringLiteral("32FC1");
        default:
            return QStringLiteral("unknown");
        }
    }

    QString storageTypeDescription(int depthType, int channels)
    {
        QString typeName;
        switch (depthType)
        {
        case CV_8U:
            typeName = QStringLiteral("8 位无符号整型");
            break;
        case CV_16U:
            typeName = QStringLiteral("16 位无符号整型");
            break;
        case CV_32F:
            typeName = QStringLiteral("32 位浮点");
            break;
        case CV_64F:
            typeName = QStringLiteral("64 位浮点");
            break;
        default:
            typeName = QStringLiteral("未知位深");
            break;
        }

        if (channels <= 1)
        {
            return QStringLiteral("%1 单通道").arg(typeName);
        }

        return QStringLiteral("%1 %2 通道").arg(typeName).arg(channels);
    }

    QString fileFormatDescription(const cv::Mat& loaded, const QString& suffix)
    {
        const QString pixelFormat = storageTypeDescription(loaded.depth(), loaded.channels());
        const QString ext = suffix.trimmed().toUpper();
        if (ext.isEmpty())
        {
            return pixelFormat;
        }
        return QStringLiteral("%1（%2）").arg(pixelFormat).arg(ext);
    }

    void appendLoadNote(QString* loadNote, const QString& note)
    {
        if (!loadNote || note.isEmpty())
        {
            return;
        }
        if (loadNote->isEmpty())
        {
            *loadNote = note;
        }
        else
        {
            loadNote->append(QStringLiteral("；%1").arg(note));
        }
    }

    bool decodeMechMindDepthImage(const cv::Mat& loaded, cv::Mat& depthMm, bool* usedAlphaMask)
    {
        if (usedAlphaMask)
        {
            *usedAlphaMask = false;
        }

        if (loaded.empty() || loaded.depth() != CV_8U || loaded.channels() < 3)
        {
            return false;
        }

        std::vector<cv::Mat> channels;
        cv::split(loaded, channels);
        if (channels.size() < 3)
        {
            return false;
        }

        const cv::Mat& gChannel = channels[1];
        const cv::Mat& rChannel = channels[2];

        cv::Mat rF;
        cv::Mat gF;
        rChannel.convertTo(rF, CV_32FC1);
        gChannel.convertTo(gF, CV_32FC1);

        depthMm.create(loaded.size(), CV_32FC1);
        depthMm.setTo(0);

        cv::Mat maskA;
        cv::Mat maskB;
        cv::compare(rChannel, 128, maskA, cv::CMP_LT);
        cv::compare(rChannel, 128, maskB, cv::CMP_GE);

        cv::Mat depthModeA = rF * 4.0f + gF * (1.0f / 64.0f) + 512.0f;
        depthModeA.copyTo(depthMm, maskA);

        cv::Mat rLow7;
        cv::bitwise_and(rChannel, cv::Scalar(127), rLow7);
        cv::Mat rLow7F;
        rLow7.convertTo(rLow7F, CV_32FC1);
        cv::Mat depthModeB = rLow7F * 2.0f + gF * (1.0f / 128.0f) + 256.0f;
        depthModeB.copyTo(depthMm, maskB);

        if (channels.size() >= 4)
        {
            cv::Mat alphaZeroMask;
            cv::compare(channels[3], 0, alphaZeroMask, cv::CMP_EQ);
            depthMm.setTo(0, alphaZeroMask);
            if (usedAlphaMask)
            {
                *usedAlphaMask = true;
            }
        }

        return true;
    }

    bool looksLikeMechMindDepthMm(const RawDepthStats& stats)
    {
        if (stats.sampleCount < 64)
        {
            return false;
        }

        return stats.medianPositive >= 50.0 && stats.maxPositive >= 100.0;
    }

    bool tryDecodeMechMindPackedDepth(const cv::Mat& loaded, cv::Mat& depthMm, bool* usedAlphaMask)
    {
        if (!decodeMechMindDepthImage(loaded, depthMm, usedAlphaMask))
        {
            return false;
        }

        const RawDepthStats stats = collectRawDepthStats(depthMm, 8);
        return looksLikeMechMindDepthMm(stats);
    }

    void fillDepthImageInfo(const cv::Mat& depthImage, RobotDepthImageInfo& info)
    {
        info.width = depthImage.cols;
        info.height = depthImage.rows;
        info.channels = depthImage.channels();

        const int stride = 4;
        const RawDepthStats stats = collectRawDepthStats(depthImage, stride);
        const int totalSamples = ((depthImage.rows + stride - 1) / stride) * ((depthImage.cols + stride - 1) / stride);
        info.sampledPixelCount = totalSamples;
        info.validPixelCount = stats.sampleCount;
        info.rawMin = stats.minPositive;
        info.rawMax = stats.maxPositive;
        info.rawMedian = stats.medianPositive;

        RobotDepthPointCloudBuilder::Options options;
        if (depthImage.type() == CV_32FC1)
        {
            options.depthScale = 1.0;
        }
        info.suggestedDepthScale = chooseDepthScale(depthImage, options, stride);

        if (stats.sampleCount == 0)
        {
            info.valid = false;
            info.errorMessage = QStringLiteral("深度图无有效像素（全为 0 或 65535 等无效值）");
            info.usageHint = QStringLiteral("请确认文件为真实深度图，而非可视化伪彩图。");
            return;
        }

        info.valid = true;

        if (depthImage.type() == CV_32FC1)
        {
            if (stats.medianPositive <= 100.0)
            {
                info.likelyUnit = QStringLiteral("米 (m)");
                info.usageHint = QStringLiteral(
                    "检测到 32 位浮点深度，raw 中位数约 %1，推测已是米制。"
                    "建议 depthScale=1.0。")
                    .arg(stats.medianPositive, 0, 'g', 6);
            }
            else
            {
                info.likelyUnit = QStringLiteral("毫米 (mm)");
                info.suggestedDepthScale = 0.001;
                info.usageHint = QStringLiteral(
                    "检测到 32 位浮点毫米深度（如梅卡曼德解码），raw 中位数约 %1 mm。"
                    "建议 depthScale=0.001（raw × 0.001 = 米）。")
                    .arg(stats.medianPositive, 0, 'g', 6);
            }
        }
        else if (depthImage.type() == CV_16UC1)
        {
            if (stats.medianPositive >= 50.0)
            {
                info.likelyUnit = QStringLiteral("毫米 (mm)");
                info.usageHint = QStringLiteral(
                    "检测到 16 位深度，raw 中位数约 %1，推测单位为毫米。"
                    "建议 depthScale=0.001（raw × 0.001 = 米）。")
                    .arg(stats.medianPositive, 0, 'g', 6);
                info.suggestedDepthScale = 0.001;
            }
            else
            {
                info.likelyUnit = QStringLiteral("需确认");
                info.usageHint = QStringLiteral(
                    "16 位深度 raw 中位数较小（%1），可能已缩放或为特殊编码。"
                    "建议 depthScale=%2，请结合设备文档确认。")
                    .arg(stats.medianPositive, 0, 'g', 6)
                    .arg(info.suggestedDepthScale, 0, 'g', 6);
            }
        }
        else if (depthImage.type() == CV_8UC1)
        {
            info.likelyUnit = QStringLiteral("8 位编码");
            info.usageHint = QStringLiteral(
                "8 位深度 raw 范围 [%1, %2]，需按设备文档设置 depthScale。"
                "当前建议 depthScale=%3。")
                .arg(stats.minPositive, 0, 'g', 6)
                .arg(stats.maxPositive, 0, 'g', 6)
                .arg(info.suggestedDepthScale, 0, 'g', 6);
        }
        else
        {
            info.likelyUnit = QStringLiteral("需确认");
            info.usageHint = QStringLiteral(
                "建议 depthScale=%1，请结合设备文档确认深度单位。")
                .arg(info.suggestedDepthScale, 0, 'g', 6);
        }
    }
}

bool RobotDepthPointCloudBuilder::loadDepthImage(
    const QString& filePath,
    cv::Mat& depthImage,
    QString& errorMessage,
    QString* loadNote,
    QString* fileFormat)
{
    errorMessage.clear();
    depthImage.release();
    if (loadNote)
    {
        loadNote->clear();
    }
    if (fileFormat)
    {
        fileFormat->clear();
    }

    if (filePath.isEmpty())
    {
        errorMessage = QStringLiteral("深度图路径为空");
        return false;
    }

    const cv::Mat loaded = cv::imread(filePath.toLocal8Bit().constData(), cv::IMREAD_UNCHANGED);
    if (loaded.empty())
    {
        errorMessage = QStringLiteral("无法读取深度图: %1").arg(filePath);
        return false;
    }

    const QString suffix = QFileInfo(filePath).suffix().toLower();
    const bool isJpeg = suffix == QLatin1String("jpg") || suffix == QLatin1String("jpeg");

    if (fileFormat)
    {
        *fileFormat = fileFormatDescription(loaded, suffix);
    }

    if (loaded.channels() == 3 || loaded.channels() == 4)
    {
        if (loaded.depth() == CV_16U)
        {
            std::vector<cv::Mat> channels;
            cv::split(loaded, channels);
            depthImage = channels.front();
            appendLoadNote(loadNote, QStringLiteral("已取首通道作为深度"));
        }
        else if (loaded.depth() == CV_8U)
        {
            cv::Mat packedDepthMm;
            bool usedAlphaMask = false;
            bool decoded = false;
            if (loaded.channels() >= 4)
            {
                decoded = decodeMechMindDepthImage(loaded, packedDepthMm, &usedAlphaMask);
            }
            else if (loaded.channels() == 3)
            {
                decoded = tryDecodeMechMindPackedDepth(loaded, packedDepthMm, &usedAlphaMask);
            }

            if (decoded)
            {
                depthImage = packedDepthMm;
                appendLoadNote(
                    loadNote,
                    QStringLiteral(
                        "已按梅卡曼德官方算法解码（mm）："
                        "R<128 → 512+R×4+G/64；R≥128 → 256+(R&0x7F)×2+G/128"));
                if (usedAlphaMask)
                {
                    appendLoadNote(loadNote, QStringLiteral("已用 Alpha 通道作有效像素掩码（Alpha=0 置为无效）"));
                }
            }
            else
            {
                cv::cvtColor(loaded, depthImage, cv::COLOR_BGR2GRAY);
                appendLoadNote(
                    loadNote,
                    isJpeg
                        ? QStringLiteral("未识别为梅卡曼德打包深度，已将 BGR 多通道转为 8 位灰度单通道")
                        : QStringLiteral("未识别为梅卡曼德打包深度，已将多通道图像转为灰度单通道"));
            }
        }
        else
        {
            cv::cvtColor(loaded, depthImage, cv::COLOR_BGR2GRAY);
            appendLoadNote(
                loadNote,
                isJpeg
                    ? QStringLiteral("已将 BGR 多通道转为 8 位灰度单通道")
                    : QStringLiteral("已将多通道图像转为灰度单通道"));
        }
    }
    else
    {
        depthImage = loaded;
        appendLoadNote(loadNote, QStringLiteral("无格式转换，直接使用文件像素"));
    }

    if (depthImage.type() != CV_8UC1 &&
        depthImage.type() != CV_16UC1 &&
        depthImage.type() != CV_32FC1)
    {
        cv::Mat converted;
        depthImage.convertTo(converted, CV_32FC1);
        depthImage = converted;
        appendLoadNote(loadNote, QStringLiteral("已将深度矩阵转换为 32 位浮点"));
    }

    return true;
}

bool RobotDepthPointCloudBuilder::analyzeDepthImage(
    const cv::Mat& depthImage,
    RobotDepthImageInfo& info)
{
    info = RobotDepthImageInfo();
    if (depthImage.empty())
    {
        info.errorMessage = QStringLiteral("深度图为空");
        return false;
    }

    fillDepthImageInfo(depthImage, info);
    return info.valid;
}

bool RobotDepthPointCloudBuilder::analyzeDepthImageFile(
    const QString& filePath,
    RobotDepthImageInfo& info,
    cv::Mat* depthImage)
{
    info = RobotDepthImageInfo();
    cv::Mat loadedDepth;
    QString loadError;
    QString loadNote;
    QString fileFormat;
    if (!loadDepthImage(filePath, loadedDepth, loadError, &loadNote, &fileFormat))
    {
        info.errorMessage = loadError;
        return false;
    }

    info.fileFormat = fileFormat;
    info.loadNote = loadNote;
    fillDepthImageInfo(loadedDepth, info);
    if (depthImage)
    {
        *depthImage = loadedDepth;
    }
    return true;
}

cv::Mat RobotDepthPointCloudBuilder::depthToDisplayBgr(const cv::Mat& depthImage)
{
    if (depthImage.empty())
    {
        return cv::Mat();
    }

    cv::Mat normalized;
    if (depthImage.type() == CV_8UC1)
    {
        depthImage.copyTo(normalized);
    }
    else
    {
        const RawDepthStats stats = collectRawDepthStats(depthImage, 1);
        if (stats.sampleCount == 0 || stats.maxPositive <= stats.minPositive)
        {
            normalized = cv::Mat::zeros(depthImage.size(), CV_8UC1);
        }
        else
        {
            normalized = cv::Mat::zeros(depthImage.size(), CV_8UC1);
            const int rows = depthImage.rows;
            const int cols = depthImage.cols;
            const double range = stats.maxPositive - stats.minPositive;
            for (int row = 0; row < rows; ++row)
            {
                for (int col = 0; col < cols; ++col)
                {
                    const double rawDepth = readRawDepth(depthImage, row, col);
                    if (isInvalidRawDepth(rawDepth, depthImage.type()))
                    {
                        continue;
                    }

                    const double normalizedValue = (rawDepth - stats.minPositive) / range;
                    normalized.at<uint8_t>(row, col) = static_cast<uint8_t>(
                        std::clamp(normalizedValue, 0.0, 1.0) * 255.0);
                }
            }
        }
    }

    cv::Mat colorized;
    cv::applyColorMap(normalized, colorized, cv::COLORMAP_TURBO);
    return colorized;
}

bool RobotDepthPointCloudBuilder::renderDepthWithMaskOverlay(
    const cv::Mat& depthImage,
    const std::vector<cv::Mat>& masks,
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

    const cv::Mat depthBgr = depthToDisplayBgr(depthImage);
    if (depthBgr.empty())
    {
        errorMessage = QStringLiteral("无法生成深度图预览");
        return false;
    }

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

    cv::Mat annotated = depthBgr.clone();
    cv::Mat overlay = cv::Mat::zeros(depthBgr.size(), CV_8UC3);

    for (size_t index = 0; index < masks.size(); ++index)
    {
        const cv::Mat& mask = masks[index];
        if (mask.empty())
        {
            continue;
        }

        cv::Mat resizedMask;
        if (mask.size() != depthBgr.size())
        {
            cv::resize(mask, resizedMask, depthBgr.size(), 0.0, 0.0, cv::INTER_NEAREST);
        }
        else
        {
            resizedMask = mask;
        }

        const cv::Scalar color = palette[index % (sizeof(palette) / sizeof(palette[0]))];
        overlay.setTo(color, resizedMask);
    }

    cv::addWeighted(annotated, 0.65, overlay, 0.35, 0.0, annotatedBgr);
    return !annotatedBgr.empty();
}

bool RobotDepthPointCloudBuilder::buildFromDepth(
    const cv::Mat& depthImage,
    const RobotPclIntrinsics& intrinsics,
    const Options& options,
    RobotColoredPointCloud& cloud,
    QString& errorMessage)
{
    errorMessage.clear();
    cloud.clear();

    if (depthImage.empty())
    {
        errorMessage = QStringLiteral("深度图为空");
        return false;
    }

    if (intrinsics.fx <= 0.0 || intrinsics.fy <= 0.0)
    {
        errorMessage = QStringLiteral("相机内参 fx/fy 无效");
        return false;
    }

    const int stride = std::max(1, options.pixelStride);
    const RawDepthStats rawStats = collectRawDepthStats(depthImage, stride);
    if (rawStats.sampleCount == 0)
    {
        errorMessage = QStringLiteral(
            "深度图无有效像素（depth=0 或无效值）。请确认文件为 16 位单通道或已正确解码的打包深度图。");
        return false;
    }

    double depthScale = options.depthScale;
    double minDepthMeters = options.minDepthMeters;
    double maxDepthMeters = options.maxDepthMeters;
    resolveBackprojectParameters(depthImage, options, stride, depthScale, minDepthMeters, maxDepthMeters);

    const cv::Mat emptyMask;
    if (!buildPointCloudInternal(
            depthImage,
            emptyMask,
            intrinsics,
            depthScale,
            minDepthMeters,
            maxDepthMeters,
            stride,
            false,
            false,
            cloud))
    {
        errorMessage = QStringLiteral(
            "深度图未生成有效点云。深度类型=%1，raw 范围 [%2, %3]（中位数=%4），"
            "depthScale=%5，有效深度范围 [%6, %7] m。"
            "16 位毫米深度请设 depthScale=0.001。")
            .arg(depthTypeLabel(depthImage.type()))
            .arg(rawStats.minPositive, 0, 'g', 6)
            .arg(rawStats.maxPositive, 0, 'g', 6)
            .arg(rawStats.medianPositive, 0, 'g', 6)
            .arg(depthScale, 0, 'g', 6)
            .arg(minDepthMeters, 0, 'g', 4)
            .arg(maxDepthMeters, 0, 'g', 4);
        return false;
    }

    if (options.resolvedDepthScale)
    {
        *options.resolvedDepthScale = depthScale;
    }

    return true;
}

bool RobotDepthPointCloudBuilder::buildFromDepthFile(
    const QString& filePath,
    const RobotPclIntrinsics& intrinsics,
    const Options& options,
    RobotColoredPointCloud& cloud,
    QString& errorMessage)
{
    cv::Mat depthImage;
    QString loadError;
    if (!loadDepthImage(filePath, depthImage, loadError))
    {
        errorMessage = loadError;
        return false;
    }

    return buildFromDepth(depthImage, intrinsics, options, cloud, errorMessage);
}

bool RobotDepthPointCloudBuilder::buildFromDepthAndMask(
    const cv::Mat& depthImage,
    const cv::Mat& featureMask,
    const RobotPclIntrinsics& intrinsics,
    const Options& options,
    RobotColoredPointCloud& cloud,
    QString& errorMessage)
{
    errorMessage.clear();
    cloud.clear();

    if (depthImage.empty())
    {
        errorMessage = QStringLiteral("深度图为空");
        return false;
    }

    if (intrinsics.fx <= 0.0 || intrinsics.fy <= 0.0)
    {
        errorMessage = QStringLiteral("相机内参 fx/fy 无效");
        return false;
    }

    const int stride = std::max(1, options.pixelStride);
    const RawDepthStats rawStats = collectRawDepthStats(depthImage, stride);
    if (rawStats.sampleCount == 0)
    {
        errorMessage = QStringLiteral(
            "深度图无有效像素（depth=0 或无效值）。请确认深度图格式与内容。");
        return false;
    }

    double depthScale = options.depthScale;
    double minDepthMeters = options.minDepthMeters;
    double maxDepthMeters = options.maxDepthMeters;
    resolveBackprojectParameters(depthImage, options, stride, depthScale, minDepthMeters, maxDepthMeters);

    if (!buildPointCloudInternal(
            depthImage,
            featureMask,
            intrinsics,
            depthScale,
            minDepthMeters,
            maxDepthMeters,
            stride,
            cloud))
    {
        errorMessage = QStringLiteral(
            "深度图未生成有效点云。深度类型=%1，raw 范围 [%2, %3]（中位数=%4），"
            "depthScale=%5，有效深度范围 [%6, %7] m。"
            "16 位毫米深度请设 depthScale=0.001；32 位 float 米制深度请设 depthScale=1.0。")
            .arg(depthTypeLabel(depthImage.type()))
            .arg(rawStats.minPositive, 0, 'g', 6)
            .arg(rawStats.maxPositive, 0, 'g', 6)
            .arg(rawStats.medianPositive, 0, 'g', 6)
            .arg(depthScale, 0, 'g', 6)
            .arg(minDepthMeters, 0, 'g', 4)
            .arg(maxDepthMeters, 0, 'g', 4);
        return false;
    }

    if (options.resolvedDepthScale)
    {
        *options.resolvedDepthScale = depthScale;
    }

    return true;
}


bool RobotDepthPointCloudBuilder::buildFeatureOnlyFromDepthAndMask(
    const cv::Mat& depthImage,
    const cv::Mat& featureMask,
    const RobotPclIntrinsics& intrinsics,
    const Options& options,
    RobotColoredPointCloud& cloud,
    QString& errorMessage)
{
    errorMessage.clear();
    cloud.clear();

    if (depthImage.empty())
    {
        errorMessage = QStringLiteral("深度图为空");
        return false;
    }
    if (featureMask.empty())
    {
        errorMessage = QStringLiteral("特征掩膜为空");
        return false;
    }
    if (intrinsics.fx <= 0.0 || intrinsics.fy <= 0.0)
    {
        errorMessage = QStringLiteral("相机内参 fx/fy 无效");
        return false;
    }

    const int stride = std::max(1, options.pixelStride);
    double depthScale = options.depthScale;
    double minDepthMeters = options.minDepthMeters;
    double maxDepthMeters = options.maxDepthMeters;
    resolveBackprojectParameters(depthImage, options, stride, depthScale, minDepthMeters, maxDepthMeters);

    if (!buildPointCloudInternal(
            depthImage,
            featureMask,
            intrinsics,
            depthScale,
            minDepthMeters,
            maxDepthMeters,
            stride,
            true,
            true,
            cloud))
    {
        errorMessage = QStringLiteral("特征掩膜内未生成有效点云");
        return false;
    }

    if (options.resolvedDepthScale)
    {
        *options.resolvedDepthScale = depthScale;
    }
    return true;
}
