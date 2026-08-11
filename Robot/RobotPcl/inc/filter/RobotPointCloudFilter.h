#ifndef _ROBOTPCL_POINT_CLOUD_FILTER_H_
#define _ROBOTPCL_POINT_CLOUD_FILTER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"

#include <QString>

enum class RobotPointCloudFilterKind
{
    VoxelGrid = 0,
    StatisticalOutlier,
    PassThroughX,
    PassThroughY,
    PassThroughZ
};

struct ROBOTPCL_API RobotPointCloudFilterParams
{
    RobotPointCloudFilterKind kind = RobotPointCloudFilterKind::VoxelGrid;
    /// VoxelGrid 边长（米）。
    double voxelLeafSize = 0.005;
    /// StatisticalOutlierRemoval。
    int meanK = 50;
    double stddevMulThresh = 1.0;
    /// PassThrough 区间（米）。
    double passMin = -1.0;
    double passMax = 1.0;
    bool passNegative = false;
};

struct ROBOTPCL_API RobotPointCloudFilterResult
{
    bool success = false;
    QString message;
    int inputPointCount = 0;
    int outputPointCount = 0;
    RobotColoredPointCloud cloud;
};

class ROBOTPCL_API RobotPointCloudFilter
{
public:
    static RobotPointCloudFilterResult apply(
        const RobotColoredPointCloud& input,
        const RobotPointCloudFilterParams& params);
};

#endif // _ROBOTPCL_POINT_CLOUD_FILTER_H_
