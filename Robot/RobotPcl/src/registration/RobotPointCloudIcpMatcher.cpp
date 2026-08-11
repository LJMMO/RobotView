#include "registration/RobotPointCloudIcpMatcher.h"

#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>

#include <array>
#include <cmath>

namespace
{
pcl::PointCloud<pcl::PointXYZRGB>::Ptr maybeDownsample(
    const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& input,
    double leafSize)
{
    if (!input || input->empty() || leafSize <= 0.0)
    {
        return input;
    }

    pcl::VoxelGrid<pcl::PointXYZRGB> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(
        static_cast<float>(leafSize),
        static_cast<float>(leafSize),
        static_cast<float>(leafSize));
    auto filtered = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    voxel.filter(*filtered);
    return filtered;
}

RobotTransform3d transformFromEigen(const Eigen::Matrix4f& matrix)
{
    std::array<double, 9> rotation = {
        matrix(0, 0), matrix(0, 1), matrix(0, 2),
        matrix(1, 0), matrix(1, 1), matrix(1, 2),
        matrix(2, 0), matrix(2, 1), matrix(2, 2)};
    std::array<double, 3> translation = {
        matrix(0, 3), matrix(1, 3), matrix(2, 3)};
    return RobotTransform3d::fromRt(rotation, translation);
}

RobotColoredPointCloud transformCloud(
    const RobotColoredPointCloud& source,
    const RobotTransform3d& transform)
{
    RobotColoredPointCloud out;
    out.reserve(source.pointCount());
    for (const auto& point : source.cloud)
    {
        const Point3d transformed = transform.transformPoint(
            Point3d{point.x, point.y, point.z});
        out.addPoint(
            static_cast<float>(transformed.x),
            static_cast<float>(transformed.y),
            static_cast<float>(transformed.z),
            point.r,
            point.g,
            point.b);
    }
    return out;
}
}

RobotPointCloudIcpResult RobotPointCloudIcpMatcher::match(
    const RobotColoredPointCloud& source,
    const RobotColoredPointCloud& target,
    const RobotPointCloudIcpParams& params)
{
    RobotPointCloudIcpResult result;
    result.sourcePointCount = source.pointCount();
    result.targetPointCount = target.pointCount();

    if (source.empty() || target.empty())
    {
        result.message = QStringLiteral("源点云或目标点云为空");
        return result;
    }

    auto sourceCloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>(source.cloud);
    auto targetCloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>(target.cloud);
    auto sourceForIcp = maybeDownsample(sourceCloud, params.voxelLeafSize);
    auto targetForIcp = maybeDownsample(targetCloud, params.voxelLeafSize);
    if (!sourceForIcp || sourceForIcp->empty() || !targetForIcp || targetForIcp->empty())
    {
        result.message = QStringLiteral("下采样后点云为空，请减小体素边长");
        return result;
    }

    result.usedSourcePoints = static_cast<int>(sourceForIcp->size());
    result.usedTargetPoints = static_cast<int>(targetForIcp->size());

    pcl::IterativeClosestPoint<pcl::PointXYZRGB, pcl::PointXYZRGB> icp;
    icp.setInputSource(sourceForIcp);
    icp.setInputTarget(targetForIcp);
    icp.setMaxCorrespondenceDistance(params.maxCorrespondenceDistance);
    icp.setMaximumIterations(params.maxIterations);
    icp.setTransformationEpsilon(params.transformationEpsilon);
    icp.setEuclideanFitnessEpsilon(params.euclideanFitnessEpsilon);

    pcl::PointCloud<pcl::PointXYZRGB> aligned;
    icp.align(aligned);
    if (!icp.hasConverged())
    {
        result.message = QStringLiteral("ICP 未收敛");
        return result;
    }

    result.transform = transformFromEigen(icp.getFinalTransformation());
    result.fitnessScore = icp.getFitnessScore();
    result.alignedCloud = transformCloud(source, result.transform);
    result.success = true;
    result.message = QStringLiteral(
        "ICP 匹配完成：fitness=%1，源 %2→%3 点，目标 %4→%5 点")
        .arg(result.fitnessScore, 0, 'g', 6)
        .arg(result.sourcePointCount)
        .arg(result.usedSourcePoints)
        .arg(result.targetPointCount)
        .arg(result.usedTargetPoints);
    return result;
}
