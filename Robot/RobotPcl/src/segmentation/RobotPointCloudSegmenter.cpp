#include "segmentation/RobotPointCloudSegmenter.h"

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/search/kdtree.h>

#include <algorithm>

namespace
{
RobotColoredPointCloud fromIndices(
    const pcl::PointCloud<pcl::PointXYZRGB>& input,
    const pcl::PointIndices& indices)
{
    RobotColoredPointCloud out;
    out.reserve(static_cast<int>(indices.indices.size()));
    for (int index : indices.indices)
    {
        if (index < 0 || index >= static_cast<int>(input.size()))
        {
            continue;
        }
        const auto& point = input[static_cast<std::size_t>(index)];
        out.addPoint(point.x, point.y, point.z, point.r, point.g, point.b);
    }
    return out;
}
}

RobotPointCloudSegmentResult RobotPointCloudSegmenter::apply(
    const RobotColoredPointCloud& input,
    const RobotPointCloudSegmentParams& params)
{
    RobotPointCloudSegmentResult result;
    result.inputPointCount = input.pointCount();
    if (input.empty())
    {
        result.message = QStringLiteral("输入点云为空");
        return result;
    }

    auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>(input.cloud);

    try
    {
        if (params.kind == RobotPointCloudSegmentKind::Plane)
        {
            if (params.planeDistanceThreshold <= 0.0)
            {
                result.message = QStringLiteral("平面距离阈值必须大于 0");
                return result;
            }

            pcl::SACSegmentation<pcl::PointXYZRGB> seg;
            seg.setOptimizeCoefficients(true);
            seg.setModelType(pcl::SACMODEL_PLANE);
            seg.setMethodType(pcl::SAC_RANSAC);
            seg.setMaxIterations(std::max(1, params.planeMaxIterations));
            seg.setDistanceThreshold(params.planeDistanceThreshold);
            seg.setInputCloud(cloud);

            pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
            pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
            seg.segment(*inliers, *coefficients);
            if (!inliers || inliers->indices.empty())
            {
                result.message = QStringLiteral("未找到平面内点");
                return result;
            }

            pcl::ExtractIndices<pcl::PointXYZRGB> extract;
            extract.setInputCloud(cloud);
            extract.setIndices(inliers);
            extract.setNegative(!params.keepPlaneInliers);
            pcl::PointCloud<pcl::PointXYZRGB> extracted;
            extract.filter(extracted);
            if (extracted.empty())
            {
                result.message = QStringLiteral("平面分割结果为空");
                return result;
            }

            RobotColoredPointCloud out;
            out.reserve(static_cast<int>(extracted.size()));
            for (const auto& point : extracted)
            {
                out.addPoint(point.x, point.y, point.z, point.r, point.g, point.b);
            }
            result.clouds.push_back(std::move(out));
            result.message = QStringLiteral("平面分割完成：输入 %1，输出 %2 点（%3）")
                .arg(result.inputPointCount)
                .arg(result.clouds.front().pointCount())
                .arg(params.keepPlaneInliers ? QStringLiteral("内点") : QStringLiteral("外点"));
            result.success = true;
            return result;
        }

        // EuclideanCluster
        if (params.clusterTolerance <= 0.0)
        {
            result.message = QStringLiteral("聚类容差必须大于 0");
            return result;
        }
        if (params.clusterMinSize < 1 || params.clusterMaxSize < params.clusterMinSize)
        {
            result.message = QStringLiteral("聚类尺寸范围无效");
            return result;
        }

        auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZRGB>>();
        tree->setInputCloud(cloud);

        std::vector<pcl::PointIndices> clusterIndices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> ec;
        ec.setClusterTolerance(params.clusterTolerance);
        ec.setMinClusterSize(params.clusterMinSize);
        ec.setMaxClusterSize(params.clusterMaxSize);
        ec.setSearchMethod(tree);
        ec.setInputCloud(cloud);
        ec.extract(clusterIndices);

        if (clusterIndices.empty())
        {
            result.message = QStringLiteral("未找到满足条件的簇");
            return result;
        }

        std::sort(
            clusterIndices.begin(),
            clusterIndices.end(),
            [](const pcl::PointIndices& a, const pcl::PointIndices& b) {
                return a.indices.size() > b.indices.size();
            });

        const int maxOut = std::max(1, params.maxClustersToOutput);
        const int count = std::min(maxOut, static_cast<int>(clusterIndices.size()));
        result.clouds.reserve(static_cast<std::size_t>(count));
        for (int index = 0; index < count; ++index)
        {
            result.clouds.push_back(fromIndices(*cloud, clusterIndices[static_cast<std::size_t>(index)]));
        }

        result.message = QStringLiteral("欧式聚类完成：共 %1 簇，输出前 %2 个")
            .arg(static_cast<int>(clusterIndices.size()))
            .arg(count);
        result.success = true;
        return result;
    }
    catch (const std::exception& exception)
    {
        result.message = QString::fromUtf8(exception.what());
        return result;
    }
}
