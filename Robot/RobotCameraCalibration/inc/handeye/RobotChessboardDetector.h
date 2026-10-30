#ifndef _ROBOTCAMERACALIBRATION_CHESSBOARD_DETECTOR_H_
#define _ROBOTCAMERACALIBRATION_CHESSBOARD_DETECTOR_H_
#include "RobotExport.h"

#include "handeye/RobotHandEyeTypes.h"

#include <opencv2/core.hpp>
#include <vector>

namespace handeye
{

class ROBOTCAMERACALIBRATION_API RobotChessboardDetector
{
public:
    static int detect(
        const cv::Mat& inputImage,
        cv::Mat& outputCornersImage,
        std::vector<cv::Point2f>& pixelCorners,
        std::vector<cv::Point3f>& worldCorners,
        const RobotCalibBoardConfig& config,
        int calibType);
};

} // namespace handeye

#endif // _ROBOTCAMERACALIBRATION_CHESSBOARD_DETECTOR_H_
