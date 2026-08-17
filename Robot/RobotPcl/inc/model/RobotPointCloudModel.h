#ifndef _ROBOTPCL_POINT_CLOUD_MODEL_H_
#define _ROBOTPCL_POINT_CLOUD_MODEL_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"
#include "model/RobotPointCloudFeatureBlock.h"
#include "model/RobotSceneModel.h"

#include <memory>
#include <vector>

class ROBOTPCL_API RobotPointCloudModel : public RobotSceneModel
{
public:
    RobotPointCloudModel(
        QString id,
        QString name,
        QString sourcePath,
        const RobotColoredPointCloud& cloud = RobotColoredPointCloud(),
        const RobotBoundingBox3d& bounds = RobotBoundingBox3d(),
        int vertexCount = -1,
        int triangleCount = -1);

    RobotSceneModelKind kind() const override;
    QString kindLabel() const override;

    const RobotColoredPointCloud& cloud() const { return cloud_; }
    RobotColoredPointCloud& cloud() { return cloud_; }
    void setCloud(const RobotColoredPointCloud& cloud);

    const std::vector<RobotPointCloudFeatureBlock>& featureBlocks() const { return featureBlocks_; }
    std::vector<RobotPointCloudFeatureBlock>& featureBlocks() { return featureBlocks_; }
    void setFeatureBlocks(std::vector<RobotPointCloudFeatureBlock> blocks);
    void clearFeatureBlocks();
    bool setFeatureBlockRelativeHeight(
        int blockIndex,
        double relativeHeightMeters,
        double featureDepthMeters,
        double bodyDepthMeters);

    /// blockIndex < 0：整体云；否则取对应特征块。失败返回空云。
    const RobotColoredPointCloud* resolveCloud(int blockIndex) const;
    RobotColoredPointCloud* resolveCloud(int blockIndex);

private:
    RobotColoredPointCloud cloud_;
    std::vector<RobotPointCloudFeatureBlock> featureBlocks_;
};

RobotBoundingBox3d ROBOTPCL_API robotBoundingBoxFromColoredPointCloud(const RobotColoredPointCloud& cloud);

std::shared_ptr<RobotPointCloudModel> ROBOTPCL_API robotCreatePointCloudModel(
    const QString& id,
    const QString& name,
    const QString& sourcePath,
    const RobotColoredPointCloud& cloud);

#endif // _ROBOTPCL_POINT_CLOUD_MODEL_H_
