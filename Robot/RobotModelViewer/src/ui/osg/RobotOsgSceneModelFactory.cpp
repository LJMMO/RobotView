#include "ui/osg/RobotOsgSceneModelFactory.h"

#include "ui/osg/RobotOsgSceneModelData.h"

#include <osg/ColorMask>
#include <osg/ComputeBoundsVisitor>
#include <osg/Depth>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/GL>
#include <osg/Group>
#include <osg/MatrixTransform>
#include <osg/PrimitiveSet>
#include <osg/Array>

#include <QString>
#include <QUuid>

#include <algorithm>
#include <cmath>

namespace
{
    QString fileBaseName(const QString& filePath)
    {
        const int slash = std::max(filePath.lastIndexOf(QLatin1Char('/')), filePath.lastIndexOf(QLatin1Char('\\')));
        return slash >= 0 ? filePath.mid(slash + 1) : filePath;
    }

    int countTrianglesInGeometry(const osg::Geometry* geometry)
    {
        if (!geometry)
        {
            return 0;
        }

        int triangleCount = 0;
        for (unsigned int i = 0; i < geometry->getNumPrimitiveSets(); ++i)
        {
            const osg::PrimitiveSet* primitiveSet = geometry->getPrimitiveSet(i);
            if (!primitiveSet)
            {
                continue;
            }

            switch (primitiveSet->getMode())
            {
            case GL_TRIANGLES:
                triangleCount += static_cast<int>(primitiveSet->getNumIndices() / 3);
                break;
            case GL_TRIANGLE_STRIP:
                if (primitiveSet->getNumIndices() >= 3)
                {
                    triangleCount += static_cast<int>(primitiveSet->getNumIndices()) - 2;
                }
                break;
            case GL_TRIANGLE_FAN:
                if (primitiveSet->getNumIndices() >= 3)
                {
                    triangleCount += static_cast<int>(primitiveSet->getNumIndices()) - 2;
                }
                break;
            default:
                break;
            }
        }

        return triangleCount;
    }

    osg::ref_ptr<osg::Geode> createPickProxyGeode(const osg::BoundingBox& bounds, float pad)
    {
        if (!bounds.valid())
        {
            return nullptr;
        }
        const osg::Vec3 min(bounds.xMin() - pad, bounds.yMin() - pad, bounds.zMin() - pad);
        const osg::Vec3 max(bounds.xMax() + pad, bounds.yMax() + pad, bounds.zMax() + pad);

        const osg::Vec3 v000(min.x(), min.y(), min.z());
        const osg::Vec3 v001(min.x(), min.y(), max.z());
        const osg::Vec3 v010(min.x(), max.y(), min.z());
        const osg::Vec3 v011(min.x(), max.y(), max.z());
        const osg::Vec3 v100(max.x(), min.y(), min.z());
        const osg::Vec3 v101(max.x(), min.y(), max.z());
        const osg::Vec3 v110(max.x(), max.y(), min.z());
        const osg::Vec3 v111(max.x(), max.y(), max.z());

        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        vertices->reserve(36);
        auto addQuad = [&vertices](const osg::Vec3& a, const osg::Vec3& b, const osg::Vec3& c, const osg::Vec3& d) {
            vertices->push_back(a);
            vertices->push_back(b);
            vertices->push_back(c);
            vertices->push_back(a);
            vertices->push_back(c);
            vertices->push_back(d);
        };

        addQuad(v000, v100, v110, v010); // -Z
        addQuad(v001, v011, v111, v101); // +Z
        addQuad(v000, v010, v011, v001); // -X
        addQuad(v100, v101, v111, v110); // +X
        addQuad(v000, v001, v101, v100); // -Y
        addQuad(v010, v110, v111, v011); // +Y

        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        geometry->setVertexArray(vertices);
        geometry->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, static_cast<int>(vertices->size())));
        geometry->setUseDisplayList(false);
        geometry->setUseVertexBufferObjects(false);

        osg::StateSet* stateSet = geometry->getOrCreateStateSet();
        stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
        osg::ref_ptr<osg::ColorMask> colorMask = new osg::ColorMask(false, false, false, false);
        stateSet->setAttribute(colorMask, osg::StateAttribute::ON);
        osg::ref_ptr<osg::Depth> depth = new osg::Depth(osg::Depth::LESS, 0.0, 1.0, false);
        stateSet->setAttributeAndModes(depth, osg::StateAttribute::ON);

        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        geode->setName("RobotSceneModelPickProxy");
        geode->addDrawable(geometry);
        return geode;
    }
}

void computeSceneModelMeshStats(osg::Node* node, int& vertexCount, int& triangleCount)
{
    vertexCount = 0;
    triangleCount = 0;
    if (!node)
    {
        return;
    }

    struct MeshStatsVisitor : public osg::NodeVisitor
    {
        MeshStatsVisitor()
            : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
        {
        }

        void apply(osg::Geode& geode) override
        {
            for (unsigned int i = 0; i < geode.getNumDrawables(); ++i)
            {
                const osg::Geometry* geometry = geode.getDrawable(i)->asGeometry();
                if (!geometry || !geometry->getVertexArray())
                {
                    continue;
                }

                vertexCount += static_cast<int>(geometry->getVertexArray()->getNumElements());
                triangleCount += countTrianglesInGeometry(geometry);
            }
        }

        int vertexCount = 0;
        int triangleCount = 0;
    };

    MeshStatsVisitor visitor;
    node->accept(visitor);
    vertexCount = visitor.vertexCount;
    triangleCount = visitor.triangleCount;
}

osg::ref_ptr<osg::MatrixTransform> wrapSceneModelNode(osg::Node* contentNode, const RobotOsgModelLoadOptions& options)
{
    if (!contentNode)
    {
        return nullptr;
    }

    osg::ComputeBoundsVisitor boundsVisitor;
    contentNode->accept(boundsVisitor);
    const osg::BoundingBox originalBounds = boundsVisitor.getBoundingBox();

    osg::Vec3d gizmoOriginLocal(0.0, 0.0, 0.0);
    osg::BoundingBox centeredBounds = originalBounds;
    if (originalBounds.valid())
    {
        const osg::Vec3d center = originalBounds.center();
        centeredBounds.xMin() -= static_cast<float>(center.x());
        centeredBounds.xMax() -= static_cast<float>(center.x());
        centeredBounds.yMin() -= static_cast<float>(center.y());
        centeredBounds.yMax() -= static_cast<float>(center.y());
        centeredBounds.zMin() -= static_cast<float>(center.z());
        centeredBounds.zMax() -= static_cast<float>(center.z());
    }

    const osg::Vec3d position = options.hasInitialPosition
        ? osg::Vec3d(options.initialPositionX, options.initialPositionY, options.initialPositionZ)
        : osg::Vec3d(0.0, 0.0, 0.0);

    int vertexCount = options.vertexCount;
    int triangleCount = options.triangleCount;
    if (vertexCount < 0 || triangleCount < 0)
    {
        int computedVertices = 0;
        int computedTriangles = 0;
        computeSceneModelMeshStats(contentNode, computedVertices, computedTriangles);
        if (vertexCount < 0)
        {
            vertexCount = computedVertices;
        }
        if (triangleCount < 0)
        {
            triangleCount = computedTriangles;
        }
    }

    const QString displayName = options.displayName.isEmpty()
        ? fileBaseName(options.sourcePath)
        : options.displayName;
    const std::string modelId = options.modelId.isEmpty()
        ? QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString()
        : options.modelId.toStdString();
    const std::string modelName = displayName.toUtf8().toStdString();
    const std::string sourcePath = options.sourcePath.toUtf8().toStdString();

    osg::ref_ptr<osg::MatrixTransform> contentOffset = new osg::MatrixTransform;
    if (!options.skipContentCentering && originalBounds.valid())
    {
        contentOffset->setMatrix(osg::Matrix::translate(-originalBounds.center()));
    }
    contentOffset->addChild(contentNode);

    osg::ref_ptr<osg::MatrixTransform> wrapper = new osg::MatrixTransform;
    wrapper->setName(std::string("RobotSceneModel:") + modelId);
    wrapper->setMatrix(osg::Matrix::translate(position));
    wrapper->addChild(contentOffset);
    // 点云用更大拾取容差（场景单位 mm），便于点选后挂载移动罗盘。
    const float pickPad = (options.kind == RobotOsgModelKind::PointCloud) ? 8.0f : 0.5f;
    if (!options.skipContentCentering)
    {
        if (osg::ref_ptr<osg::Geode> pickProxy = createPickProxyGeode(centeredBounds, pickPad))
        {
            wrapper->addChild(pickProxy);
        }
    }
    else if (originalBounds.valid())
    {
        if (osg::ref_ptr<osg::Geode> pickProxy = createPickProxyGeode(originalBounds, pickPad))
        {
            wrapper->addChild(pickProxy);
        }
    }

    osg::ref_ptr<RobotOsgSceneModelData> modelData = new RobotOsgSceneModelData(
        modelId,
        modelName,
        sourcePath,
        options.kind,
        position,
        originalBounds,
        gizmoOriginLocal,
        vertexCount,
        triangleCount,
        options.hasEditableSolid);
    modelData->attachTransform(wrapper.get());
    if (options.hasInitialRotation)
    {
        modelData->setRotation(osg::Vec3d(
            options.initialRotationX,
            options.initialRotationY,
            options.initialRotationZ));
    }
    wrapper->setUserData(modelData);

    // 物体附着罗盘在选中时由 SelectionManager 挂载，未选中不显示。

    return wrapper;
}

bool replaceSceneModelContent(
    osg::MatrixTransform* wrapper,
    osg::Node* newContentNode,
    int vertexCount,
    int triangleCount,
    bool preserveContentOffset)
{
    if (!wrapper || !newContentNode || wrapper->getNumChildren() == 0)
    {
        return false;
    }

    RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper);
    if (!modelData)
    {
        return false;
    }

    osg::MatrixTransform* contentOffset = dynamic_cast<osg::MatrixTransform*>(wrapper->getChild(0));
    if (!contentOffset)
    {
        return false;
    }

    osg::ComputeBoundsVisitor boundsVisitor;
    newContentNode->accept(boundsVisitor);
    const osg::BoundingBox originalBounds = boundsVisitor.getBoundingBox();

    contentOffset->removeChildren(0, contentOffset->getNumChildren());
    if (!preserveContentOffset)
    {
        if (originalBounds.valid())
        {
            contentOffset->setMatrix(osg::Matrix::translate(-originalBounds.center()));
        }
        else
        {
            contentOffset->setMatrix(osg::Matrix::identity());
        }
    }
    contentOffset->addChild(newContentNode);

    osg::BoundingBox pickBounds;
    if (preserveContentOffset)
    {
        osg::ComputeBoundsVisitor offsetBoundsVisitor;
        contentOffset->accept(offsetBoundsVisitor);
        const osg::BoundingBox offsetLocalBounds = offsetBoundsVisitor.getBoundingBox();
        const osg::Matrixd offsetMatrix = contentOffset->getMatrix();
        if (offsetLocalBounds.valid())
        {
            for (unsigned int corner = 0; corner < 8; ++corner)
            {
                pickBounds.expandBy(offsetLocalBounds.corner(corner) * offsetMatrix);
            }
        }
    }
    else
    {
        pickBounds = originalBounds;
        if (originalBounds.valid())
        {
            const osg::Vec3d center = originalBounds.center();
            pickBounds.xMin() -= static_cast<float>(center.x());
            pickBounds.xMax() -= static_cast<float>(center.x());
            pickBounds.yMin() -= static_cast<float>(center.y());
            pickBounds.yMax() -= static_cast<float>(center.y());
            pickBounds.zMin() -= static_cast<float>(center.z());
            pickBounds.zMax() -= static_cast<float>(center.z());
        }
    }

    for (unsigned int childIndex = 1; childIndex < wrapper->getNumChildren(); ++childIndex)
    {
        osg::Node* child = wrapper->getChild(childIndex);
        if (child && child->getName() == "RobotSceneModelPickProxy")
        {
            wrapper->removeChild(childIndex);
            break;
        }
    }

    const float pickPad = (modelData->kind() == RobotOsgModelKind::PointCloud) ? 8.0f : 0.5f;
    if (osg::ref_ptr<osg::Geode> pickProxy = createPickProxyGeode(pickBounds, pickPad))
    {
        wrapper->addChild(pickProxy);
    }

    if (vertexCount < 0 || triangleCount < 0)
    {
        int computedVertices = 0;
        int computedTriangles = 0;
        computeSceneModelMeshStats(newContentNode, computedVertices, computedTriangles);
        if (vertexCount < 0)
        {
            vertexCount = computedVertices;
        }
        if (triangleCount < 0)
        {
            triangleCount = computedTriangles;
        }
    }

    modelData->setBounds(originalBounds);
    modelData->setMeshStats(vertexCount, triangleCount);

    // 罗盘仅在选中时显示，替换网格后不自动挂载。
    return true;
}
