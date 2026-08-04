#ifndef _ROBOTVIEW_OSG_MESH_BUILDER_H_
#define _ROBOTVIEW_OSG_MESH_BUILDER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"
#include "mesh/RobotOcctMeshData.h"

#include <QColor>

#include <osg/Node>
#include <osg/ref_ptr>

// faceColor 为空时使用默认绿色；传入时使用该颜色（如 URDF material）。
osg::ref_ptr<osg::Node> buildOsgNodeFromOcctMesh(
    const RobotOcctMeshData& mesh,
    const QColor* faceColor = nullptr);
osg::ref_ptr<osg::Node> buildOsgNodeFromColoredPointCloud(const RobotColoredPointCloud& cloud);

#endif // _ROBOTVIEW_OSG_MESH_BUILDER_H_
