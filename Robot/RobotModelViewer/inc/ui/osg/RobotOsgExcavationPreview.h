#ifndef _ROBOTVIEW_OSG_EXCAVATION_PREVIEW_H_
#define _ROBOTVIEW_OSG_EXCAVATION_PREVIEW_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelEditTool.h"

#include <osg/Geode>
#include <osg/Group>
#include <osg/MatrixTransform>
#include <osg/Vec3d>
#include <osg/ref_ptr>

class ROBOTMODELVIEWER_API RobotOsgExcavationPreview
{
public:
    osg::Group* root() const { return root_.get(); }

    void attachTo(osg::Group* parent);
    void clear();
    void updateToolPreview(
        RobotOsgModelEditTool tool,
        const osg::Vec3d& worldPoint,
        const osg::Vec3d& worldNormalIntoBody,
        double primarySize);

private:
    osg::ref_ptr<osg::Group> root_;
    osg::ref_ptr<osg::MatrixTransform> transform_;
    osg::ref_ptr<osg::Geode> geode_;
};

#endif // _ROBOTVIEW_OSG_EXCAVATION_PREVIEW_H_
