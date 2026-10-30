#include "ui/osg/RobotOsgModelRenderManager.h"

#include "ui/osg/RobotOsgModelInfo.h"
#include "ui/osg/RobotOsgSceneModelData.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <osg/Geode>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/Image>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/StateSet>
#include <osg/Texture2D>
#include <osgDB/ReadFile>

namespace
{
    constexpr const char* kPickProxyGeodeName = "RobotSceneModelPickProxy";

    bool isPickProxyGeode(const osg::Geode& geode)
    {
        return geode.getName() == kPickProxyGeodeName;
    }

    void applyFaceColorToGeometry(osg::Geometry* geometry, const osg::Vec4& faceColor)
    {
        if (!geometry)
        {
            return;
        }

        osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
        colors->push_back(faceColor);
        geometry->setColorArray(colors, osg::Array::BIND_OVERALL);

        osg::StateSet* stateSet = geometry->getOrCreateStateSet();
        stateSet->removeTextureAttribute(0, osg::StateAttribute::TEXTURE);
        stateSet->setMode(GL_LIGHTING, osg::StateAttribute::ON);

        osg::ref_ptr<osg::Material> material = new osg::Material;
        material->setColorMode(osg::Material::OFF);
        material->setAmbient(osg::Material::FRONT_AND_BACK, faceColor * 0.35f);
        material->setDiffuse(osg::Material::FRONT_AND_BACK, faceColor);
        material->setSpecular(osg::Material::FRONT_AND_BACK, osg::Vec4(0.15f, 0.15f, 0.15f, 1.0f));
        material->setShininess(osg::Material::FRONT_AND_BACK, 16.0f);
        stateSet->setAttributeAndModes(material, osg::StateAttribute::ON);
    }

    void applyDefaultMaterial(osg::Geometry* geometry)
    {
        if (!geometry)
        {
            return;
        }

        const QColor defaultColor = robotOsgDefaultModelColor();
        applyFaceColorToGeometry(
            geometry,
            osg::Vec4(
                defaultColor.redF(),
                defaultColor.greenF(),
                defaultColor.blueF(),
                1.0f));
    }

    void assignBoxTextureCoords(osg::Geometry* geometry, const osg::BoundingBox& bounds)
    {
        osg::Vec3Array* vertices = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
        if (!vertices || !bounds.valid())
        {
            return;
        }

        const float spanX = std::max(bounds.xMax() - bounds.xMin(), 1e-4f);
        const float spanZ = std::max(bounds.zMax() - bounds.zMin(), 1e-4f);

        osg::ref_ptr<osg::Vec2Array> texCoords = new osg::Vec2Array;
        texCoords->reserve(vertices->size());
        for (const osg::Vec3& vertex : *vertices)
        {
            texCoords->push_back(osg::Vec2(
                (vertex.x() - bounds.xMin()) / spanX,
                (vertex.z() - bounds.zMin()) / spanZ));
        }

        geometry->setTexCoordArray(0, texCoords, osg::Array::BIND_PER_VERTEX);
    }

    osg::BoundingBox computeGeometryBounds(osg::Geometry* geometry)
    {
        osg::BoundingBox bounds;
        if (osg::Vec3Array* vertices = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray()))
        {
            for (const osg::Vec3& vertex : *vertices)
            {
                bounds.expandBy(vertex);
            }
        }
        return bounds;
    }

    struct ModelRenderVisitor : public osg::NodeVisitor
    {
        explicit ModelRenderVisitor(osg::NodeVisitor::TraversalMode mode)
            : osg::NodeVisitor(mode)
        {
        }

        void apply(osg::Geode& geode) override
        {
            if (isPickProxyGeode(geode))
            {
                return;
            }

            for (unsigned int index = 0; index < geode.getNumDrawables(); ++index)
            {
                if (osg::Geometry* geometry = geode.getDrawable(index)->asGeometry())
                {
                    geometries_.push_back(geometry);
                }
            }
        }

        std::vector<osg::ref_ptr<osg::Geometry>> geometries_;
    };
}

void RobotOsgModelRenderManager::setContentRoot(osg::Group* contentRoot)
{
    contentRoot_ = contentRoot;
}

osg::Node* RobotOsgModelRenderManager::findModelContentNode(const QString& modelId) const
{
    if (!contentRoot_ || modelId.isEmpty())
    {
        return nullptr;
    }

    const std::string targetId = modelId.toStdString();
    for (unsigned int index = 0; index < contentRoot_->getNumChildren(); ++index)
    {
        osg::MatrixTransform* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot_->getChild(index));
        if (!wrapper)
        {
            continue;
        }

        RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
        if (!modelData || modelData->id() != targetId)
        {
            continue;
        }

        if (wrapper->getNumChildren() > 0)
        {
            return wrapper->getChild(0);
        }
        return wrapper;
    }

    return nullptr;
}

void RobotOsgModelRenderManager::applyColorToNode(osg::Node* modelRoot, const QColor& color)
{
    if (!modelRoot)
    {
        return;
    }

    ModelRenderVisitor visitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
    modelRoot->accept(visitor);

    for (osg::Geometry* geometry : visitor.geometries_)
    {
        applyFaceColorToGeometry(
            geometry,
            osg::Vec4(
                color.redF(),
                color.greenF(),
                color.blueF(),
                color.alphaF()));
    }
}

void RobotOsgModelRenderManager::applyTextureToNode(osg::Node* modelRoot, const QString& imagePath)
{
    if (!modelRoot || imagePath.isEmpty())
    {
        return;
    }

    osg::ref_ptr<osg::Image> image = osgDB::readRefImageFile(imagePath.toLocal8Bit().constData());
    if (!image)
    {
        return;
    }

    osg::ref_ptr<osg::Texture2D> texture = new osg::Texture2D;
    texture->setImage(image);
    texture->setFilter(osg::Texture::MIN_FILTER, osg::Texture::LINEAR_MIPMAP_LINEAR);
    texture->setFilter(osg::Texture::MAG_FILTER, osg::Texture::LINEAR);
    texture->setWrap(osg::Texture::WRAP_S, osg::Texture::REPEAT);
    texture->setWrap(osg::Texture::WRAP_T, osg::Texture::REPEAT);

    ModelRenderVisitor visitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
    modelRoot->accept(visitor);

    for (osg::Geometry* geometry : visitor.geometries_)
    {
        if (!geometry)
        {
            continue;
        }

        const osg::BoundingBox bounds = computeGeometryBounds(geometry);
        assignBoxTextureCoords(geometry, bounds);

        osg::StateSet* stateSet = geometry->getOrCreateStateSet();
        stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
        stateSet->setTextureAttributeAndModes(0, texture, osg::StateAttribute::ON);
    }
}

void RobotOsgModelRenderManager::resetNodeAppearance(osg::Node* modelRoot)
{
    if (!modelRoot)
    {
        return;
    }

    ModelRenderVisitor visitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
    modelRoot->accept(visitor);

    for (osg::Geometry* geometry : visitor.geometries_)
    {
        if (!geometry)
        {
            continue;
        }

        applyDefaultMaterial(geometry);
        geometry->setTexCoordArray(0, nullptr);
    }
}

void RobotOsgModelRenderManager::applyModelColor(const QString& modelId, const QColor& color)
{
    if (osg::Node* modelRoot = findModelContentNode(modelId))
    {
        applyColorToNode(modelRoot, color);
    }
}

void RobotOsgModelRenderManager::applyModelTexture(const QString& modelId, const QString& imagePath)
{
    if (osg::Node* modelRoot = findModelContentNode(modelId))
    {
        applyTextureToNode(modelRoot, imagePath);
    }
}

void RobotOsgModelRenderManager::clearModelRender(const QString& modelId)
{
    if (osg::Node* modelRoot = findModelContentNode(modelId))
    {
        resetNodeAppearance(modelRoot);
    }
}
