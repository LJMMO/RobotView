#ifndef _ROBOTPCL_POINT_CLOUD_ICP_MATCHER_H_
#define _ROBOTPCL_POINT_CLOUD_ICP_MATCHER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"
#include "core/RobotTransform3d.h"

#include <QString>

struct ROBOTPCL_API RobotPointCloudIcpParams
{
    /// 最大对应距离（米）。
    double maxCorrespondenceDistance = 0.05;
    int maxIterations = 50;
    double transformationEpsilon = 1.0e-8;
    double euclideanFitnessEpsilon = 1.0e-6;
    /// 体素下采样边长（米）；<=0 表示不下采样。
    double voxelLeafSize = 0.005;
};

struct ROBOTPCL_API RobotPointCloudIcpResult
{
    bool success = false;
    QString message;
    /// 将 source 对齐到 target 的刚体变换（米 / 欧拉度制 Pose）。
    RobotTransform3d transform = RobotTransform3d::identity();
    double fitnessScore = 0.0;
    int sourcePointCount = 0;
    int targetPointCount = 0;
    int usedSourcePoints = 0;
    int usedTargetPoints = 0;
    /// 应用 transform 后的源点云（彩色）。
    RobotColoredPointCloud alignedCloud;
};

class ROBOTPCL_API RobotPointCloudIcpMatcher
{
public:
    static RobotPointCloudIcpResult match(
        const RobotColoredPointCloud& source,
        const RobotColoredPointCloud& target,
        const RobotPointCloudIcpParams& params = RobotPointCloudIcpParams());
};

#endif // _ROBOTPCL_POINT_CLOUD_ICP_MATCHER_H_
