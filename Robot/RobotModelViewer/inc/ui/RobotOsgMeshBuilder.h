#ifndef _ROBOTVIEW_OSG_MESH_BUILDER_H_

#define _ROBOTVIEW_OSG_MESH_BUILDER_H_

#include "RobotExport.h"



#include "core/RobotColoredPointCloud.h"

#include "mesh/RobotOcctMeshData.h"



#include <QColor>



#include <osg/Node>

#include <osg/ref_ptr>



#include <array>

#include <vector>



// faceColor 为空时使用默认绿色；传入时使用该颜色（如 URDF material）。

osg::ref_ptr<osg::Node> buildOsgNodeFromOcctMesh(

    const RobotOcctMeshData& mesh,

    const QColor* faceColor = nullptr,

    bool useImportedNormals = false);

osg::ref_ptr<osg::Node> buildOsgNodeFromColoredPointCloud(const RobotColoredPointCloud& cloud);

/// 二次曲面网格（毫米，与点云存储单位一致）。半透明、双面，颜色与黄色本体点区分。

osg::ref_ptr<osg::Node> buildOsgNodeFromTriangleMeshMm(

    const std::vector<std::array<float, 3>>& verticesMm,

    const std::vector<unsigned int>& triangleIndices);



#endif // _ROBOTVIEW_OSG_MESH_BUILDER_H_

