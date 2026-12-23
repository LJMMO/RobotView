#ifndef _ROBOTPCL_FEATURE_SURFACE_FITTER_H_

#define _ROBOTPCL_FEATURE_SURFACE_FITTER_H_

#include "RobotExport.h"



#include "core/RobotColoredPointCloud.h"



#include <QString>



#include <array>

#include <vector>



struct ROBOTPCL_API RobotFeatureSurfaceFitParams

{

    /// 特征周围取本体点的三维搜索半径（毫米）。

    double distanceMm = 15.0;

    /// 保留字段。提取时整朵特征点云都不计入本体，不再使用该半径。

    double featureExcludeRadiusMm = 1.5;

    int minBodyPoints = 30;

    /// 高度场网格的目标格宽（毫米）。实际格宽落在点距的 1.2 倍到 2.5 倍之间，并尽量靠近该步长。

    double meshStepMm = 2.0;

    /// 相对二次曲面的高度残差超过该值（毫米）的格点会被删除。实际门槛还与残差的中位绝对偏差取较大者。一轮删点超过三成则放弃，避免把弯曲表面收成平面。

    double maxResidualMm = 0.5;

    /// 保留字段。飞点改为按高度场分格判断，不再使用邻域点数。

    int outlierNeighborCount = 16;

    /// 保留字段。飞点改为按高度场分格判断，不再使用该倍数。

    double outlierStdRatio = 1.0;

    /// 按残差删点并重拟合的次数上限。

    int maxResidualIterations = 3;

};



struct ROBOTPCL_API RobotFeatureSurfaceMesh

{

    /// 顶点坐标（毫米），与点云同一坐标系。

    std::vector<std::array<float, 3>> vertices;

    /// 每三个索引一个三角形。

    std::vector<unsigned int> triangleIndices;



    bool empty() const

    {

        return vertices.empty() || triangleIndices.size() < 3;

    }

};



struct ROBOTPCL_API RobotFeatureSurfaceFitResult

{

    bool success = false;

    QString message;

    int bodyPointCount = 0;

    /// 局部二次曲面 z = a x^2 + b xy + c y^2 + d x + e y + f 的系数。

    std::array<double, 6> coefficients{};

    /// 拟合残差均方根（毫米）。

    double rmsMm = 0.0;

    /// 局部坐标系：原点与轴向（毫米），二次式在该系的 uv 上成立。

    bool hasFrame = false;

    std::array<double, 3> origin{};

    std::array<double, 3> axisU{};

    std::array<double, 3> axisV{};

    std::array<double, 3> axisN{};

    double uMin = 0.0;

    double uMax = 0.0;

    double vMin = 0.0;

    double vMax = 0.0;

    /// 黄色本体邻域点（飞点与大残差点已去除）。

    RobotColoredPointCloud bodyCloud;

    /// 沿切平面分格得到的三角网格，顶点仍是测量点。

    RobotFeatureSurfaceMesh mesh;

    int removedFlyingPointCount = 0;

    int removedResidualPointCount = 0;

};



/// 提取特征周围本体点，按切平面高度场三角化后拟合局部二次曲面（不是平面）。

class ROBOTPCL_API RobotFeatureSurfaceFitter

{

public:

    /// 只提取特征周围的本体点（黄色），不拟合。

    static RobotFeatureSurfaceFitResult extract(

        const RobotColoredPointCloud& bodyCloud,

        const RobotColoredPointCloud& featureCloud,

        const RobotFeatureSurfaceFitParams& params = RobotFeatureSurfaceFitParams());



    static RobotFeatureSurfaceFitResult fit(

        const RobotColoredPointCloud& bodyCloud,

        const RobotColoredPointCloud& featureCloud,

        const RobotFeatureSurfaceFitParams& params = RobotFeatureSurfaceFitParams());

};



#endif // _ROBOTPCL_FEATURE_SURFACE_FITTER_H_

