#ifndef _ROBOTVIEW_OSG_SCENE_MODEL_DATA_H_
#define _ROBOTVIEW_OSG_SCENE_MODEL_DATA_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelInfo.h"

#include <osg/BoundingBox>
#include <osg/MatrixTransform>
#include <osg/Node>
#include <osg/Referenced>
#include <osg/Vec3d>

#include <string>

class ROBOTMODELVIEWER_API RobotOsgSceneModelData : public osg::Referenced
{
public:
    RobotOsgSceneModelData(
        const std::string& id,
        const std::string& name,
        const std::string& sourcePath,
        RobotOsgModelKind kind,
        const osg::Vec3d& position,
        const osg::BoundingBox& bounds,
        const osg::Vec3d& gizmoOriginLocal,
        int vertexCount,
        int triangleCount,
        bool hasEditableSolid = false);

    const std::string& id() const { return id_; }
    const std::string& name() const { return name_; }
    const std::string& sourcePath() const { return sourcePath_; }
    RobotOsgModelKind kind() const { return kind_; }
    const osg::Vec3d& position() const { return position_; }
    const osg::Vec3d& rotation() const { return rotation_; }
    const osg::BoundingBox& bounds() const { return bounds_; }
    const osg::Vec3d& gizmoOriginLocal() const { return gizmoOriginLocal_; }
    int vertexCount() const { return vertexCount_; }
    int triangleCount() const { return triangleCount_; }
    bool hasEditableSolid() const { return hasEditableSolid_; }

    osg::MatrixTransform* transformNode() const { return transformNode_.get(); }

    void attachTransform(osg::MatrixTransform* transform);
    void setPosition(const osg::Vec3d& position);
    void setRotation(const osg::Vec3d& rotation);
    void applyTransformMatrix();
    void syncFromMatrix();
    // 直接写入场景矩阵，并仅同步 position_/rotation_ 供 UI，不经欧拉重写矩阵。
    void setTransformMatrix(const osg::Matrixd& matrix);
    void setMeshStats(int vertexCount, int triangleCount);
    void setBounds(const osg::BoundingBox& bounds);

    RobotOsgModelInfo toModelInfo() const;

    static RobotOsgSceneModelData* fromNode(osg::Node* node);
    static RobotOsgSceneModelData* findInNodePath(const osg::NodePath& nodePath);

private:
    std::string id_;
    std::string name_;
    std::string sourcePath_;
    RobotOsgModelKind kind_ = RobotOsgModelKind::Unknown;
    osg::Vec3d position_;
    osg::Vec3d rotation_;
    osg::BoundingBox bounds_;
    osg::Vec3d gizmoOriginLocal_;
    int vertexCount_ = -1;
    int triangleCount_ = -1;
    bool hasEditableSolid_ = false;
    osg::ref_ptr<osg::MatrixTransform> transformNode_;
};

#endif // _ROBOTVIEW_OSG_SCENE_MODEL_DATA_H_
