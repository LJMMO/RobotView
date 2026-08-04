#include "model/RobotSceneModel.h"

bool RobotBoundingBox3d::valid() const
{
    return maxX >= minX && maxY >= minY && maxZ >= minZ;
}

Point3d RobotBoundingBox3d::center() const
{
    return {
        (minX + maxX) * 0.5,
        (minY + maxY) * 0.5,
        (minZ + maxZ) * 0.5
    };
}

RobotSceneModel::RobotSceneModel(
    QString id,
    QString name,
    QString sourcePath,
    const RobotBoundingBox3d& bounds,
    int vertexCount,
    int triangleCount)
    : id_(std::move(id))
    , name_(std::move(name))
    , sourcePath_(std::move(sourcePath))
    , bounds_(bounds)
    , vertexCount_(vertexCount)
    , triangleCount_(triangleCount)
{
}

void RobotSceneModel::setName(const QString& name)
{
    name_ = name;
}

void RobotSceneModel::setSourcePath(const QString& sourcePath)
{
    sourcePath_ = sourcePath;
}

void RobotSceneModel::setPose(const Pose6d& pose)
{
    pose_ = pose;
}

void RobotSceneModel::setBounds(const RobotBoundingBox3d& bounds)
{
    bounds_ = bounds;
}

void RobotSceneModel::setMeshStats(int vertexCount, int triangleCount)
{
    vertexCount_ = vertexCount;
    triangleCount_ = triangleCount;
}

RobotSceneModelKind RobotCadMeshModel::kind() const
{
    return RobotSceneModelKind::CadMesh;
}

QString RobotCadMeshModel::kindLabel() const
{
    return robotSceneModelKindLabel(RobotSceneModelKind::CadMesh);
}

RobotCadMeshModel::RobotCadMeshModel(
    QString id,
    QString name,
    QString sourcePath,
    const RobotBoundingBox3d& bounds,
    int vertexCount,
    int triangleCount)
    : RobotSceneModel(
          std::move(id),
          std::move(name),
          std::move(sourcePath),
          bounds,
          vertexCount,
          triangleCount)
{
}

QString robotSceneModelKindLabel(RobotSceneModelKind kind)
{
    switch (kind)
    {
    case RobotSceneModelKind::PointCloud:
        return QStringLiteral("点云");
    case RobotSceneModelKind::CadMesh:
        return QStringLiteral("CAD 模型");
    default:
        return QStringLiteral("未知模型");
    }
}

RobotDataKind robotDataKindFromSceneModelKind(RobotSceneModelKind kind)
{
    switch (kind)
    {
    case RobotSceneModelKind::PointCloud:
        return RobotDataKind::PointCloud;
    case RobotSceneModelKind::CadMesh:
        return RobotDataKind::CadModel;
    default:
        return RobotDataKind::SceneObject;
    }
}

std::shared_ptr<RobotSceneModel> robotCreateSceneModel(
    RobotSceneModelKind kind,
    const QString& id,
    const QString& name,
    const QString& sourcePath,
    const RobotBoundingBox3d& bounds,
    int vertexCount,
    int triangleCount)
{
    switch (kind)
    {
    case RobotSceneModelKind::CadMesh:
        return std::make_shared<RobotCadMeshModel>(id, name, sourcePath, bounds, vertexCount, triangleCount);
    case RobotSceneModelKind::PointCloud:
        // Concrete point-cloud models (with PCL data) live in RobotPcl.
        return nullptr;
    default:
        return nullptr;
    }
}
