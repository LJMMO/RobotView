#include "handeye/RobotChessboardDetector.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace handeye
{
namespace
{
    bool detectChessboardPattern(
        const cv::Mat& gray,
        cv::Size patternSize,
        std::vector<cv::Point2f>& corners)
    {
        const int classicFlags =
            cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK;

        if (cv::findChessboardCorners(gray, patternSize, corners, classicFlags))
        {
            return true;
        }

        corners.clear();
        if (cv::findChessboardCorners(
                gray,
                patternSize,
                corners,
                cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE))
        {
            return true;
        }

        corners.clear();
        if (cv::findChessboardCornersSB(
                gray,
                patternSize,
                corners,
                cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_EXHAUSTIVE))
        {
            return true;
        }

        return false;
    }

    bool detectChessboardWithFallback(
        const cv::Mat& gray,
        int cols,
        int rows,
        cv::Size& detectedPattern,
        std::vector<cv::Point2f>& corners)
    {
        const cv::Size primarySize(cols, rows);
        const cv::Size swappedSize(rows, cols);

        const auto tryDetect = [&](const cv::Mat& image, cv::Size patternSize) -> bool {
            std::vector<cv::Point2f> candidateCorners;
            if (!detectChessboardPattern(image, patternSize, candidateCorners))
            {
                return false;
            }

            corners = std::move(candidateCorners);
            detectedPattern = patternSize;
            return true;
        };

        if (tryDetect(gray, primarySize) || tryDetect(gray, swappedSize))
        {
            return true;
        }

        cv::Mat equalized;
        cv::equalizeHist(gray, equalized);
        if (tryDetect(equalized, primarySize) || tryDetect(equalized, swappedSize))
        {
            return true;
        }

        cv::Mat blurred;
        cv::GaussianBlur(gray, blurred, cv::Size(3, 3), 0.0);
        if (tryDetect(blurred, primarySize) || tryDetect(blurred, swappedSize))
        {
            return true;
        }

        cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(2.0, cv::Size(8, 8));
        cv::Mat enhanced;
        clahe->apply(gray, enhanced);
        if (tryDetect(enhanced, primarySize) || tryDetect(enhanced, swappedSize))
        {
            return true;
        }

        return false;
    }
}

int RobotChessboardDetector::detect(
    const cv::Mat& inputImage,
    cv::Mat& outputCornersImage,
    std::vector<cv::Point2f>& pixelCorners,
    std::vector<cv::Point3f>& worldCorners,
    const RobotCalibBoardConfig& config,
    int calibType)
{
    pixelCorners.clear();
    worldCorners.clear();

    if (inputImage.empty() || config.cols <= 0 || config.rows <= 0 || config.squareSizeMm <= 0.0)
    {
        return -1;
    }

    cv::Mat gray;
    if (inputImage.channels() != 1)
    {
        cv::cvtColor(inputImage, gray, cv::COLOR_BGR2GRAY);
    }
    else
    {
        gray = inputImage;
    }

    std::vector<cv::Point2f> allPixelCorners;
    cv::Size detectedPattern(config.cols, config.rows);
    bool found = detectChessboardWithFallback(gray, config.cols, config.rows, detectedPattern, allPixelCorners);

    if (found)
    {
        cv::cornerSubPix(
            gray,
            allPixelCorners,
            cv::Size(11, 11),
            cv::Size(-1, -1),
            cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001));
    }

    cv::cvtColor(gray, outputCornersImage, cv::COLOR_GRAY2RGB);
    cv::drawChessboardCorners(
        outputCornersImage,
        detectedPattern,
        allPixelCorners,
        found);

    if (!found)
    {
        return 0;
    }

    const int detectedCols = detectedPattern.width;
    const int detectedRows = detectedPattern.height;
    const float squareSize = static_cast<float>(config.squareSizeMm);

    std::vector<cv::Point3f> allWorldCorners;
    if (config.pattern == CalibPattern::Chessboard || config.pattern == CalibPattern::CirclesSymmetric)
    {
        for (int row = 0; row < detectedRows; ++row)
        {
            for (int col = 0; col < detectedCols; ++col)
            {
                allWorldCorners.emplace_back(col * squareSize, row * squareSize, 0.0f);
            }
        }
    }
    else
    {
        for (int row = 0; row < detectedRows; ++row)
        {
            if (row % 2 == 0)
            {
                for (int col = 0; col < detectedCols; ++col)
                {
                    allWorldCorners.emplace_back(col * squareSize, static_cast<float>((row * squareSize) / 2.0f), 0.0f);
                }
            }
            else
            {
                for (int col = 0; col < detectedCols; ++col)
                {
                    allWorldCorners.emplace_back(
                        col * squareSize + squareSize / 2.0f,
                        static_cast<float>((row * squareSize) / 2.0f),
                        0.0f);
                }
            }
        }
    }

    if (calibType == 0)
    {
        for (size_t i = 0; i < allPixelCorners.size(); ++i)
        {
            const auto divNum = static_cast<int>((i - i % 4) / 4);
            if (divNum != 1 && divNum != 3)
            {
                pixelCorners.push_back(allPixelCorners[i]);
                worldCorners.push_back(allWorldCorners[i]);
            }
        }
    }
    else if (calibType == 1)
    {
        pixelCorners = allPixelCorners;
        worldCorners = allWorldCorners;
    }
    else
    {
        return -1;
    }

    return 1;
}

} // namespace handeye
