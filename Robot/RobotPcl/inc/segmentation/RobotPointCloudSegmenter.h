#ifndef _ROBOTPCL_POINT_CLOUD_SEGMENTER_H_
#define _ROBOTPCL_POINT_CLOUD_SEGMENTER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"

#include <QString>
#include <vector>

enum class RobotPointCloudSegmentKind
{
    Plane = 0,
    EuclideanCluster
};

struct ROBOTPCL_API RobotPointCloudSegmentParams
{
    RobotPointCloudSegmentKind kind = RobotPointCloudSegmentKind::Plane;
    /// 平面 RANSAC。
    double planeDistanceThreshold = 0.01;
    int planeMaxIterations = 1000;
    /// true=保留平面内点；false=保留平面外点。
    bool keepPlaneInliers = true;
    /// 欧式聚类。
    double clusterTolerance = 0.02;
    int clusterMinSize = 50;
    int clusterMaxSize = 250000;
    /// 最多输出多少个簇（按点数降序）。
    int maxClustersToOutput = 5;
};

struct ROBOTPCL_API RobotPointCloudSegmentResult
{
    bool success = false;
    QString message;
    int inputPointCount = 0;
    std::vector<RobotColoredPointCloud> clouds;
};

class ROBOTPCL_API RobotPointCloudSegmenter
{
public:
    static RobotPointCloudSegmentResult apply(
        const RobotColoredPointCloud& input,
        const RobotPointCloudSegmentParams& params);
};

#endif // _ROBOTPCL_POINT_CLOUD_SEGMENTER_H_
