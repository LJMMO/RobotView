#ifndef _ROBOTPCL_COLORED_POINT_CLOUD_H_
#define _ROBOTPCL_COLORED_POINT_CLOUD_H_
#include "RobotExport.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstdint>

struct ROBOTPCL_API RobotColoredPointCloud
{
    using PointT = pcl::PointXYZRGB;
    using CloudT = pcl::PointCloud<PointT>;
    using NormalT = pcl::Normal;
    using NormalCloudT = pcl::PointCloud<NormalT>;

    CloudT cloud;
    /// 与 cloud 等长时有效；为空表示尚未估计法向。
    NormalCloudT normals;

    bool empty() const
    {
        return cloud.empty();
    }

    int pointCount() const
    {
        return static_cast<int>(cloud.size());
    }

    bool hasNormals() const
    {
        return !normals.empty() && normals.size() == cloud.size();
    }

    void clear()
    {
        cloud.clear();
        normals.clear();
    }

    void clearNormals()
    {
        normals.clear();
    }

    void reserve(int n)
    {
        if (n > 0)
        {
            cloud.reserve(static_cast<std::size_t>(n));
        }
    }

    void addPoint(float x, float y, float z, std::uint8_t r, std::uint8_t g, std::uint8_t b)
    {
        PointT point;
        point.x = x;
        point.y = y;
        point.z = z;
        point.r = r;
        point.g = g;
        point.b = b;
        cloud.push_back(point);
        // 增点后法向失效
        normals.clear();
    }

    void append(const RobotColoredPointCloud& other)
    {
        if (other.cloud.empty())
        {
            return;
        }
        cloud.insert(cloud.end(), other.cloud.begin(), other.cloud.end());
        normals.clear();
    }
};

#endif // _ROBOTPCL_COLORED_POINT_CLOUD_H_
