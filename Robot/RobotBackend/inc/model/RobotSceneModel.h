#ifndef _ROBOTBACKEND_SCENE_MODEL_H_
#define _ROBOTBACKEND_SCENE_MODEL_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "data/RobotDataObject.h"

#include <QString>
#include <memory>

enum class RobotSceneModelKind
{
    Unknown = 0,
    PointCloud,
    CadMesh
};

struct ROBOTBACKEND_API RobotBoundingBox3d
{
    double minX = 0.0;
    double minY = 0.0;
    double minZ = 0.0;
    double maxX = 0.0;
    double maxY = 0.0;
    double maxZ = 0.0;

    bool valid() const;
    Point3d center() const;
};

// 三维场景模型后端基类。点云、STEP/CAD 等具体模型类型均继承此类。
class ROBOTBACKEND_API RobotSceneModel
{
public:
    virtual ~RobotSceneModel() = default;

    virtual RobotSceneModelKind kind() const = 0;
    virtual QString kindLabel() const = 0;

    const QString& id() const { return id_; }
    const QString& name() const { return name_; }
    const QString& sourcePath() const { return sourcePath_; }
    const Pose6d& pose() const { return pose_; }
    const RobotBoundingBox3d& bounds() const { return bounds_; }
    int vertexCount() const { return vertexCount_; }
    int triangleCount() const { return triangleCount_; }

    void setName(const QString& name);
    void setSourcePath(const QString& sourcePath);
    void setPose(const Pose6d& pose);
    void setBounds(const RobotBoundingBox3d& bounds);
    void setMeshStats(int vertexCount, int triangleCount);

protected:
    RobotSceneModel(
        QString id,
        QString name,
        QString sourcePath,
        const RobotBoundingBox3d& bounds = RobotBoundingBox3d(),
        int vertexCount = -1,
        int triangleCount = -1);

    QString id_;
    QString name_;
    QString sourcePath_;
    Pose6d pose_;
    RobotBoundingBox3d bounds_;
    int vertexCount_ = -1;
    int triangleCount_ = -1;
};

class ROBOTBACKEND_API RobotCadMeshModel : public RobotSceneModel
{
public:
    RobotCadMeshModel(
        QString id,
        QString name,
        QString sourcePath,
        const RobotBoundingBox3d& bounds = RobotBoundingBox3d(),
        int vertexCount = -1,
        int triangleCount = -1);

    RobotSceneModelKind kind() const override;
    QString kindLabel() const override;
};

QString ROBOTBACKEND_API robotSceneModelKindLabel(RobotSceneModelKind kind);
RobotDataKind ROBOTBACKEND_API robotDataKindFromSceneModelKind(RobotSceneModelKind kind);

std::shared_ptr<RobotSceneModel> ROBOTBACKEND_API robotCreateSceneModel(
    RobotSceneModelKind kind,
    const QString& id,
    const QString& name,
    const QString& sourcePath,
    const RobotBoundingBox3d& bounds = RobotBoundingBox3d(),
    int vertexCount = -1,
    int triangleCount = -1);

#endif // _ROBOTBACKEND_SCENE_MODEL_H_
