#ifndef _ROBOTVIEW_OSG_MODEL_RENDER_MANAGER_H_
#define _ROBOTVIEW_OSG_MODEL_RENDER_MANAGER_H_
#include "RobotExport.h"

#include <QColor>
#include <QString>

#include <osg/ref_ptr>

namespace osg
{
class Group;
class Node;
}

class ROBOTMODELVIEWER_API RobotOsgSceneModelData;

// Whole-model color/texture via osg::Material / osg::Texture2D on mesh drawables.
class ROBOTMODELVIEWER_API RobotOsgModelRenderManager
{
public:
    void setContentRoot(osg::Group* contentRoot);

    void applyModelColor(const QString& modelId, const QColor& color);
    void applyModelTexture(const QString& modelId, const QString& imagePath);
    void clearModelRender(const QString& modelId);

private:
    osg::Node* findModelContentNode(const QString& modelId) const;
    void applyColorToNode(osg::Node* modelRoot, const QColor& color);
    void applyTextureToNode(osg::Node* modelRoot, const QString& imagePath);
    void resetNodeAppearance(osg::Node* modelRoot);

    osg::ref_ptr<osg::Group> contentRoot_;
};

#endif // _ROBOTVIEW_OSG_MODEL_RENDER_MANAGER_H_
