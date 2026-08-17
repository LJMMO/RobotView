#ifndef _ROBOTPCL_POINT_CLOUD_FEATURE_BLOCK_H_
#define _ROBOTPCL_POINT_CLOUD_FEATURE_BLOCK_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"

#include <QString>

/// YOLO 等分割得到的局部特征点云块（仅特征点，不含背景）。
struct ROBOTPCL_API RobotPointCloudFeatureBlock
{
    QString id;
    QString label;
    RobotColoredPointCloud cloud;

    /// 相对高度结果（米）；由轨迹规划「计算特征高度」写入。
    bool hasRelativeHeight = false;
    double relativeHeightMeters = 0.0;
    double featureDepthMeters = 0.0;
    double bodyDepthMeters = 0.0;
};

#endif // _ROBOTPCL_POINT_CLOUD_FEATURE_BLOCK_H_
