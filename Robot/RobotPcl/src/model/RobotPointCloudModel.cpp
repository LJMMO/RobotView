#include "model/RobotPointCloudModel.h"

#include <algorithm>
#include <cmath>
#include <limits>

RobotSceneModelKind RobotPointCloudModel::kind() const
{
    return RobotSceneModelKind::PointCloud;
}

QString RobotPointCloudModel::kindLabel() const
{
    return robotSceneModelKindLabel(RobotSceneModelKind::PointCloud);
}

RobotPointCloudModel::RobotPointCloudModel(
    QString id,
    QString name,
    QString sourcePath,
    const RobotColoredPointCloud& cloud,
    const RobotBoundingBox3d& bounds,
    int vertexCount,
    int triangleCount)
    : RobotSceneModel(
          std::move(id),
          std::move(name),
          std::move(sourcePath),
          bounds.valid() ? bounds : robotBoundingBoxFromColoredPointCloud(cloud),
          vertexCount >= 0 ? vertexCount : cloud.pointCount(),
          triangleCount)
    , cloud_(cloud)
{
}

void RobotPointCloudModel::setCloud(const RobotColoredPointCloud& cloud)
{
    cloud_ = cloud;
    setBounds(robotBoundingBoxFromColoredPointCloud(cloud));
    setMeshStats(cloud.pointCount(), triangleCount());
}

void RobotPointCloudModel::setFeatureBlocks(std::vector<RobotPointCloudFeatureBlock> blocks)
{
    featureBlocks_ = std::move(blocks);
}

void RobotPointCloudModel::clearFeatureBlocks()
{
    featureBlocks_.clear();
}

bool RobotPointCloudModel::setFeatureBlockRelativeHeight(
    int blockIndex,
    double relativeHeightMeters,
    double featureDepthMeters,
    double bodyDepthMeters)
{
    if (blockIndex < 0 || static_cast<size_t>(blockIndex) >= featureBlocks_.size())
    {
        return false;
    }
    auto& block = featureBlocks_[static_cast<size_t>(blockIndex)];
    block.hasRelativeHeight = true;
    block.relativeHeightMeters = relativeHeightMeters;
    block.featureDepthMeters = featureDepthMeters;
    block.bodyDepthMeters = bodyDepthMeters;
    return true;
}

const RobotColoredPointCloud* RobotPointCloudModel::resolveCloud(int blockIndex) const
{
    if (blockIndex < 0)
    {
        return &cloud_;
    }
    if (static_cast<size_t>(blockIndex) >= featureBlocks_.size())
    {
        return nullptr;
    }
    return &featureBlocks_[static_cast<size_t>(blockIndex)].cloud;
}

RobotColoredPointCloud* RobotPointCloudModel::resolveCloud(int blockIndex)
{
    return const_cast<RobotColoredPointCloud*>(
        static_cast<const RobotPointCloudModel*>(this)->resolveCloud(blockIndex));
}

RobotBoundingBox3d robotBoundingBoxFromColoredPointCloud(const RobotColoredPointCloud& cloud)
{
    RobotBoundingBox3d bounds;
    if (cloud.empty())
    {
        return bounds;
    }

    float minX = std::numeric_limits<float>::max();
    float minY = std::numeric_limits<float>::max();
    float minZ = std::numeric_limits<float>::max();
    float maxX = std::numeric_limits<float>::lowest();
    float maxY = std::numeric_limits<float>::lowest();
    float maxZ = std::numeric_limits<float>::lowest();

    for (const auto& point : cloud.cloud)
    {
        const float x = point.x;
        const float y = point.y;
        const float z = point.z;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        {
            continue;
        }

        minX = std::min(minX, x);
        minY = std::min(minY, y);
        minZ = std::min(minZ, z);
        maxX = std::max(maxX, x);
        maxY = std::max(maxY, y);
        maxZ = std::max(maxZ, z);
    }

    if (minX > maxX || minY > maxY || minZ > maxZ)
    {
        return RobotBoundingBox3d();
    }

    bounds.minX = minX;
    bounds.minY = minY;
    bounds.minZ = minZ;
    bounds.maxX = maxX;
    bounds.maxY = maxY;
    bounds.maxZ = maxZ;
    return bounds;
}

std::shared_ptr<RobotPointCloudModel> robotCreatePointCloudModel(
    const QString& id,
    const QString& name,
    const QString& sourcePath,
    const RobotColoredPointCloud& cloud)
{
    if (id.isEmpty())
    {
        return nullptr;
    }

    return std::make_shared<RobotPointCloudModel>(id, name, sourcePath, cloud);
}
