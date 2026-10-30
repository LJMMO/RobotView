#ifndef _ROBOTVIEW_OSG_SCENE_MODEL_FACTORY_H_
#define _ROBOTVIEW_OSG_SCENE_MODEL_FACTORY_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelInfo.h"

#include <osg/MatrixTransform>
#include <osg/Node>
#include <osg/ref_ptr>

osg::ref_ptr<osg::MatrixTransform> wrapSceneModelNode(osg::Node* contentNode, const RobotOsgModelLoadOptions& options);

void ROBOTMODELVIEWER_API computeSceneModelMeshStats(osg::Node* node, int& vertexCount, int& triangleCount);

bool ROBOTMODELVIEWER_API replaceSceneModelContent(
    osg::MatrixTransform* wrapper,
    osg::Node* newContentNode,
    int vertexCount,
    int triangleCount,
    bool preserveContentOffset = false);

#endif // _ROBOTVIEW_OSG_SCENE_MODEL_FACTORY_H_
