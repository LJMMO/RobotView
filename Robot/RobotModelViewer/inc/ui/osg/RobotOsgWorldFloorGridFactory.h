#ifndef _ROBOTVIEW_OSG_WORLD_FLOOR_GRID_FACTORY_H_
#define _ROBOTVIEW_OSG_WORLD_FLOOR_GRID_FACTORY_H_
#include "RobotExport.h"

#include "model/RobotWorldFloorGrid.h"

#include <osg/Group>
#include <osg/ref_ptr>

constexpr const char* kRobotWorldFloorGridNodeName = "RobotWorldFloorGrid";

osg::ref_ptr<osg::Group> createWorldFloorGrid(const RobotWorldFloorGridParams& params);
void updateWorldFloorGrid(osg::Group* floorRoot, const RobotWorldFloorGridParams& params);

#endif // _ROBOTVIEW_OSG_WORLD_FLOOR_GRID_FACTORY_H_
