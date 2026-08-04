#ifndef _ROBOTVIEW_OSG_WORLD_AXES_FACTORY_H_
#define _ROBOTVIEW_OSG_WORLD_AXES_FACTORY_H_
#include "RobotExport.h"

#include <osg/Group>
#include <osg/ref_ptr>

// OSG 无独立 WorldAxes 节点；常用 osg::Shape(Cylinder/Cone) 或 osgManipulator::TranslateAxisDragger 默认线框几何。
osg::ref_ptr<osg::Group> createWorldAxes(float axisLength = 80.0f);

#endif // _ROBOTVIEW_OSG_WORLD_AXES_FACTORY_H_
