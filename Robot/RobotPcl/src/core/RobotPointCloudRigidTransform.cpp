#include "core/RobotPointCloudRigidTransform.h"

#include <array>

RobotColoredPointCloud RobotPointCloudRigidTransform::apply(
    const RobotColoredPointCloud& input,
    const RobotTransform3d& transform)
{
    RobotColoredPointCloud output;
    if (input.empty())
    {
        return output;
    }

    const bool keepNormals = input.hasNormals();
    const auto rotation = transform.rotation();
    output.cloud.reserve(input.cloud.size());
    if (keepNormals)
    {
        output.normals.reserve(input.normals.size());
    }

    for (std::size_t index = 0; index < input.cloud.size(); ++index)
    {
        const auto& source = input.cloud[index];
        const Point3d transformed = transform.transformPoint(Point3d{source.x, source.y, source.z});

        RobotColoredPointCloud::PointT point;
        point.x = static_cast<float>(transformed.x);
        point.y = static_cast<float>(transformed.y);
        point.z = static_cast<float>(transformed.z);
        point.r = source.r;
        point.g = source.g;
        point.b = source.b;
        output.cloud.push_back(point);

        if (!keepNormals)
        {
            continue;
        }

        const auto& sourceNormal = input.normals[index];
        const std::array<double, 3> normal{
            sourceNormal.normal_x,
            sourceNormal.normal_y,
            sourceNormal.normal_z};
        const std::array<double, 3> rotated = MathUtils::rotationMultiplyVector(rotation, normal);

        RobotColoredPointCloud::NormalT transformedNormal;
        transformedNormal.normal_x = static_cast<float>(rotated[0]);
        transformedNormal.normal_y = static_cast<float>(rotated[1]);
        transformedNormal.normal_z = static_cast<float>(rotated[2]);
        transformedNormal.curvature = sourceNormal.curvature;
        output.normals.push_back(transformedNormal);
    }

    return output;
}
