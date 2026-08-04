#ifndef _ROBOTPCL_SURFACE_RASTER_PLANNER_H_
#define _ROBOTPCL_SURFACE_RASTER_PLANNER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"
#include "core/RobotTypes.h"

#include <QString>
#include <vector>

struct ROBOTPCL_API RobotSurfaceRasterPlanParams
{
    /// 体素下采样边长（米）
    double voxelLeafMeters = 0.003;
    /// 光栅行距（米）
    double lineSpacingMeters = 0.008;
    /// 沿行点距（米）
    double pointSpacingMeters = 0.006;
    /// 接触偏置：沿法向抬起（米，指向外侧）
    double standoffMeters = 0.002;
    /// 接近/离开额外抬高（米）
    double approachHeightMeters = 0.020;
    bool zigzag = true;
    bool flipNormal = false;
    bool addApproachRetreat = true;
    /// 仅使用偏红特征点（整体云兼容）；特征块云可保持 false
    bool featurePointsOnly = false;
    int minPoints = 30;
};

struct ROBOTPCL_API RobotSurfaceRasterPlanResult
{
    bool success = false;
    QString message;
    std::vector<Pose6d> poses;
    int inputPointCount = 0;
    int usedPointCount = 0;
    int lineCount = 0;
};

class ROBOTPCL_API RobotSurfaceRasterPlanner
{
public:
    /// 输入点云坐标单位为米；输出 Pose6d 与输入同一坐标系。
    static RobotSurfaceRasterPlanResult plan(
        const RobotColoredPointCloud& cloud,
        const RobotSurfaceRasterPlanParams& params = RobotSurfaceRasterPlanParams());
};

#endif // _ROBOTPCL_SURFACE_RASTER_PLANNER_H_
