#ifndef _ROBOTVIEW_OSG_MODEL_SURFACE_PICKER_H_
#define _ROBOTVIEW_OSG_MODEL_SURFACE_PICKER_H_
#include "RobotExport.h"

#include <QString>

#include <osg/Matrix>
#include <osg/MatrixTransform>
#include <osg/Vec3d>

namespace osg
{
class Group;
class Node;
}

namespace osgViewer
{
class Viewer;
}

struct ROBOTMODELVIEWER_API RobotOsgModelSurfaceHit
{
    bool valid = false;
    osg::MatrixTransform* wrapper = nullptr;
    osg::Matrixd wrapperWorldMatrix;
    osg::Vec3d worldPoint;
    osg::Vec3d worldNormal;
    osg::Vec3d shapePoint;
    osg::Vec3d shapeNormal;
};

class ROBOTMODELVIEWER_API RobotOsgModelSurfacePicker
{
public:
    void setViewer(osgViewer::Viewer* viewer);
    void setContentRoot(osg::Group* contentRoot);

    RobotOsgModelSurfaceHit pickModelSurface(
        const QString& modelId,
        int x,
        int y,
        int widgetHeight) const;

    /// 射线拾取任意带 OCCT 实体的 CAD 模型（仿 JLZN HSOpSelectAperture）。
    RobotOsgModelSurfaceHit pickAnyCadModelSurface(int x, int y, int widgetHeight) const;

    static osg::MatrixTransform* findModelWrapper(osg::Group* contentRoot, const QString& modelId);

    /// OCCT shape 坐标 → 场景世界坐标（wrapper × contentOffset）。
    static osg::Matrixd computeModelShapeToWorldMatrix(osg::MatrixTransform* wrapper);

private:
    osgViewer::Viewer* viewer_ = nullptr;
    osg::Group* contentRoot_ = nullptr;
};

#endif // _ROBOTVIEW_OSG_MODEL_SURFACE_PICKER_H_
