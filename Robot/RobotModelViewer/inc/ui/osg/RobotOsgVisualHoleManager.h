#ifndef _ROBOTVIEW_OSG_VISUAL_HOLE_MANAGER_H_
#define _ROBOTVIEW_OSG_VISUAL_HOLE_MANAGER_H_
#include "RobotExport.h"

#include <QString>

#include <osg/Vec3d>
#include <osg/ref_ptr>

#include <vector>

namespace osg
{
class Group;
class MatrixTransform;
class Node;
}

struct ROBOTMODELVIEWER_API RobotOsgVisualHoleRecord
{
    osg::Vec3d localPoint;
    osg::Vec3d localAxis;
    double radius = 0.0;
    double depth = 0.0;
};

// 方案 D：仅视觉挖洞（贴花 + 网格着色器暗化），不修改 CAD 实体。
class ROBOTMODELVIEWER_API RobotOsgVisualHoleManager
{
public:
    static constexpr int kHoleDataTextureUnit = 1;

    bool addHole(
        const QString& modelId,
        osg::MatrixTransform* wrapper,
        const RobotOsgVisualHoleRecord& record);

    void clearHoles(const QString& modelId, osg::MatrixTransform* wrapper);
    void removeModel(const QString& modelId);
    void clearAll();

    int holeCount(const QString& modelId) const;

    void rebuildModelOverlay(osg::MatrixTransform* wrapper);

private:
    osg::MatrixTransform* contentOffsetOf(osg::MatrixTransform* wrapper) const;
    osg::Node* meshNodeOf(osg::MatrixTransform* contentOffset) const;
    osg::Group* ensureOverlayRoot(osg::MatrixTransform* contentOffset);
    osg::Node* buildDecalNode(const RobotOsgVisualHoleRecord& record) const;
    void rebuildDecals(osg::Group* overlayRoot, const std::vector<RobotOsgVisualHoleRecord>& holes);
    void applyMeshHoleShader(osg::Node* meshNode, const std::vector<RobotOsgVisualHoleRecord>& holes);

    std::vector<RobotOsgVisualHoleRecord>& holesForModel(const QString& modelId);

    std::vector<RobotOsgVisualHoleRecord> emptyHoles_;
    std::vector<std::pair<QString, std::vector<RobotOsgVisualHoleRecord>>> modelHoles_;
};

#endif // _ROBOTVIEW_OSG_VISUAL_HOLE_MANAGER_H_
