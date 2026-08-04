#include "ui/osg/RobotOsgSceneModelData.h"

#include <osg/Matrix>
#include <osg/Node>

#include <cmath>

#include <QString>

namespace
{
    QString toQString(const std::string& value)
    {
        return QString::fromUtf8(value.c_str());
    }

    osg::Matrixd rotationMatrixFromEulerDegrees(const osg::Vec3d& rotation)
    {
        return osg::Matrixd::rotate(osg::DegreesToRadians(rotation.z()), osg::Vec3d(0.0, 0.0, 1.0)) *
               osg::Matrixd::rotate(osg::DegreesToRadians(rotation.y()), osg::Vec3d(0.0, 1.0, 0.0)) *
               osg::Matrixd::rotate(osg::DegreesToRadians(rotation.x()), osg::Vec3d(1.0, 0.0, 0.0));
    }

    osg::Vec3d eulerDegreesFromRotationMatrix(const osg::Matrixd& rotationMatrix)
    {
        const double r20 = rotationMatrix(2, 0);
        const double sy = std::sqrt(rotationMatrix(0, 0) * rotationMatrix(0, 0) + rotationMatrix(1, 0) * rotationMatrix(1, 0));
        double rx = 0.0;
        double ry = 0.0;
        double rz = 0.0;

        if (sy >= 1e-6)
        {
            rx = std::atan2(rotationMatrix(2, 1), rotationMatrix(2, 2));
            ry = std::atan2(-r20, sy);
            rz = std::atan2(rotationMatrix(1, 0), rotationMatrix(0, 0));
        }
        else
        {
            rx = std::atan2(-rotationMatrix(1, 2), rotationMatrix(1, 1));
            ry = std::atan2(-r20, sy);
            rz = 0.0;
        }

        return osg::Vec3d(
            osg::RadiansToDegrees(rx),
            osg::RadiansToDegrees(ry),
            osg::RadiansToDegrees(rz));
    }
}

RobotOsgSceneModelData::RobotOsgSceneModelData(
    const std::string& id,
    const std::string& name,
    const std::string& sourcePath,
    RobotOsgModelKind kind,
    const osg::Vec3d& position,
    const osg::BoundingBox& bounds,
    const osg::Vec3d& gizmoOriginLocal,
    int vertexCount,
    int triangleCount,
    bool hasEditableSolid)
    : id_(id)
    , name_(name)
    , sourcePath_(sourcePath)
    , kind_(kind)
    , position_(position)
    , bounds_(bounds)
    , gizmoOriginLocal_(gizmoOriginLocal)
    , vertexCount_(vertexCount)
    , triangleCount_(triangleCount)
    , hasEditableSolid_(hasEditableSolid)
{
}

void RobotOsgSceneModelData::attachTransform(osg::MatrixTransform* transform)
{
    transformNode_ = transform;
}

void RobotOsgSceneModelData::setPosition(const osg::Vec3d& position)
{
    position_ = position;
    if (!transformNode_)
    {
        return;
    }

    // 只改平移，保留当前旋转，避免欧拉往返改写姿态。
    osg::Matrixd matrix = transformNode_->getMatrix();
    matrix.setTrans(position_);
    transformNode_->setMatrix(matrix);
}

void RobotOsgSceneModelData::setRotation(const osg::Vec3d& rotation)
{
    rotation_ = rotation;
    applyTransformMatrix();
}

void RobotOsgSceneModelData::applyTransformMatrix()
{
    if (!transformNode_)
    {
        return;
    }

    // OSG 行向量约定：位姿为 R * T（T*R 会把平移一起转掉）。
    const osg::Matrixd matrix =
        rotationMatrixFromEulerDegrees(rotation_) * osg::Matrixd::translate(position_);
    transformNode_->setMatrix(matrix);
}

void RobotOsgSceneModelData::syncFromMatrix()
{
    if (!transformNode_)
    {
        return;
    }

    const osg::Matrixd matrix = transformNode_->getMatrix();
    position_ = matrix.getTrans();

    // 用四元数提取旋转再转欧拉，仅更新 UI/后端缓存，不回写矩阵。
    osg::Matrixd rotationMatrix;
    matrix.getRotate().get(rotationMatrix);
    rotation_ = eulerDegreesFromRotationMatrix(rotationMatrix);
}

void RobotOsgSceneModelData::setTransformMatrix(const osg::Matrixd& matrix)
{
    if (transformNode_)
    {
        transformNode_->setMatrix(matrix);
    }
    syncFromMatrix();
}

RobotOsgModelInfo RobotOsgSceneModelData::toModelInfo() const
{
    RobotOsgModelInfo info;
    info.id = toQString(id_);
    info.name = toQString(name_);
    info.sourcePath = toQString(sourcePath_);
    info.kind = kind_;
    info.positionX = position_.x();
    info.positionY = position_.y();
    info.positionZ = position_.z();
    info.rotationX = rotation_.x();
    info.rotationY = rotation_.y();
    info.rotationZ = rotation_.z();

    if (bounds_.valid())
    {
        info.boundsMinX = bounds_.xMin();
        info.boundsMinY = bounds_.yMin();
        info.boundsMinZ = bounds_.zMin();
        info.boundsMaxX = bounds_.xMax();
        info.boundsMaxY = bounds_.yMax();
        info.boundsMaxZ = bounds_.zMax();
    }

    info.vertexCount = vertexCount_;
    info.triangleCount = triangleCount_;
    info.hasEditableSolid = hasEditableSolid_;
    return info;
}

void RobotOsgSceneModelData::setMeshStats(int vertexCount, int triangleCount)
{
    vertexCount_ = vertexCount;
    triangleCount_ = triangleCount;
}

void RobotOsgSceneModelData::setBounds(const osg::BoundingBox& bounds)
{
    bounds_ = bounds;
}

RobotOsgSceneModelData* RobotOsgSceneModelData::fromNode(osg::Node* node)
{
    if (!node)
    {
        return nullptr;
    }

    return dynamic_cast<RobotOsgSceneModelData*>(node->getUserData());
}

RobotOsgSceneModelData* RobotOsgSceneModelData::findInNodePath(const osg::NodePath& nodePath)
{
    for (auto it = nodePath.rbegin(); it != nodePath.rend(); ++it)
    {
        if (auto* modelData = fromNode(*it))
        {
            return modelData;
        }
    }

    return nullptr;
}
