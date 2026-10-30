#include "filter/RobotPointCloudFilter.h"

#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>

namespace
{
RobotColoredPointCloud fromPclCloud(const pcl::PointCloud<pcl::PointXYZRGB>& input)
{
    RobotColoredPointCloud out;
    out.reserve(static_cast<int>(input.size()));
    for (const auto& point : input)
    {
        out.addPoint(point.x, point.y, point.z, point.r, point.g, point.b);
    }
    return out;
}
}

RobotPointCloudFilterResult RobotPointCloudFilter::apply(
    const RobotColoredPointCloud& input,
    const RobotPointCloudFilterParams& params)
{
    RobotPointCloudFilterResult result;
    result.inputPointCount = input.pointCount();
    if (input.empty())
    {
        result.message = QStringLiteral("输入点云为空");
        return result;
    }

    auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>(input.cloud);
    pcl::PointCloud<pcl::PointXYZRGB> filtered;

    try
    {
        switch (params.kind)
        {
        case RobotPointCloudFilterKind::VoxelGrid:
        {
            if (params.voxelLeafSize <= 0.0)
            {
                result.message = QStringLiteral("体素边长必须大于 0");
                return result;
            }
            pcl::VoxelGrid<pcl::PointXYZRGB> voxel;
            voxel.setInputCloud(cloud);
            const float leaf = static_cast<float>(params.voxelLeafSize);
            voxel.setLeafSize(leaf, leaf, leaf);
            voxel.filter(filtered);
            result.message = QStringLiteral("体素滤波完成：%1 → %2 点")
                .arg(result.inputPointCount)
                .arg(static_cast<int>(filtered.size()));
            break;
        }
        case RobotPointCloudFilterKind::StatisticalOutlier:
        {
            if (params.meanK < 2)
            {
                result.message = QStringLiteral("邻域点数 meanK 至少为 2");
                return result;
            }
            pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> sor;
            sor.setInputCloud(cloud);
            sor.setMeanK(params.meanK);
            sor.setStddevMulThresh(params.stddevMulThresh);
            sor.filter(filtered);
            result.message = QStringLiteral("统计离群点滤波完成：%1 → %2 点")
                .arg(result.inputPointCount)
                .arg(static_cast<int>(filtered.size()));
            break;
        }
        case RobotPointCloudFilterKind::PassThroughX:
        case RobotPointCloudFilterKind::PassThroughY:
        case RobotPointCloudFilterKind::PassThroughZ:
        {
            if (params.passMin > params.passMax)
            {
                result.message = QStringLiteral("PassThrough 下限不能大于上限");
                return result;
            }
            const char* field =
                params.kind == RobotPointCloudFilterKind::PassThroughX ? "x"
                : (params.kind == RobotPointCloudFilterKind::PassThroughY ? "y" : "z");
            pcl::PassThrough<pcl::PointXYZRGB> pass;
            pass.setInputCloud(cloud);
            pass.setFilterFieldName(field);
            pass.setFilterLimits(
                static_cast<float>(params.passMin),
                static_cast<float>(params.passMax));
            pass.setNegative(params.passNegative);
            pass.filter(filtered);
            result.message = QStringLiteral("直通滤波(%1)完成：%2 → %3 点")
                .arg(QString::fromLatin1(field))
                .arg(result.inputPointCount)
                .arg(static_cast<int>(filtered.size()));
            break;
        }
        }
    }
    catch (const std::exception& exception)
    {
        result.message = QString::fromUtf8(exception.what());
        return result;
    }

    if (filtered.empty())
    {
        result.message = QStringLiteral("滤波结果为空，请调整参数");
        return result;
    }

    result.cloud = fromPclCloud(filtered);
    result.outputPointCount = result.cloud.pointCount();
    result.success = true;
    return result;
}
