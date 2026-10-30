#include "ui/osg/RobotOsgCadFeaturePickController.h"

#include "part/RobotOcctEdgeDiscretizer.h"
#include "part/RobotOcctEdgePicker.h"
#include "part/RobotOcctFaceHighlightMesh.h"
#include "part/RobotOcctFacePicker.h"
#include "solid/RobotOcctEditableSolid.h"
#include "solid/RobotOcctSolidStore.h"
#include "ui/osg/RobotOsgSceneModelData.h"

#include <osg/BlendFunc>
#include <osg/Geometry>
#include <osg/StateSet>
#include <osgViewer/Viewer>

#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>

namespace
{
osg::Vec3d transformPoint(const osg::Matrixd& matrix, const gp_Pnt& point)
{
    const osg::Vec3d local(point.X(), point.Y(), point.Z());
    return local * matrix;
}

gp_Pnt shapePointFromSurfaceHit(
    const osg::Matrixd& shapeToWorld,
    const RobotOsgModelSurfaceHit& hit)
{
    const osg::Matrixd worldToShape = osg::Matrixd::inverse(shapeToWorld);
    const osg::Vec3d shapePoint = hit.worldPoint * worldToShape;
    return gp_Pnt(shapePoint.x(), shapePoint.y(), shapePoint.z());
}
} // namespace

RobotOsgCadFeaturePickController::RobotOsgCadFeaturePickController(QObject* parent)
    : QObject(parent)
{
}

void RobotOsgCadFeaturePickController::setViewer(
    osgViewer::Viewer* viewer,
    osg::Group* contentRoot,
    osg::Group* overlayRoot)
{
    viewer_ = viewer;
    contentRoot_ = contentRoot;
    overlayRoot_ = overlayRoot;
    surfacePicker_.setViewer(viewer);
    surfacePicker_.setContentRoot(contentRoot);
}

void RobotOsgCadFeaturePickController::setTargetModelId(const QString& modelId)
{
    targetModelId_ = modelId;
}

void RobotOsgCadFeaturePickController::setModelShapeToWorldMatrix(const osg::Matrixd& matrix)
{
    modelShapeToWorld_ = matrix;
}

void RobotOsgCadFeaturePickController::setPickMode(PickMode mode)
{
    if (mode == PickMode::Idle)
    {
        clearHighlight();
    }
    pickMode_ = mode;
}

bool RobotOsgCadFeaturePickController::resolveCadSurfaceHit(
    int x,
    int y,
    int widgetHeight,
    RobotOsgModelSurfaceHit& hit,
    QString& modelId,
    osg::Matrixd& shapeToWorld) const
{
    modelId = targetModelId_;
    shapeToWorld = modelShapeToWorld_;
    if (!modelId.isEmpty())
    {
        hit = surfacePicker_.pickModelSurface(targetModelId_, x, y, widgetHeight);
        if (hit.valid && hit.wrapper)
        {
            shapeToWorld = RobotOsgModelSurfacePicker::computeModelShapeToWorldMatrix(hit.wrapper);
        }
    }
    else
    {
        hit = surfacePicker_.pickAnyCadModelSurface(x, y, widgetHeight);
        if (hit.valid && hit.wrapper)
        {
            if (RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(hit.wrapper))
            {
                modelId = QString::fromUtf8(modelData->id().c_str());
            }
            shapeToWorld = hit.wrapperWorldMatrix;
        }
    }
    return hit.valid && !modelId.isEmpty();
}

void RobotOsgCadFeaturePickController::clearHighlight()
{
    if (highlightGeode_ && overlayRoot_)
    {
        overlayRoot_->removeChild(highlightGeode_.get());
        highlightGeode_ = nullptr;
    }
    lastHighlightModelId_.clear();
    lastHighlightFeatureIndex_ = -1;
    lastHighlightEdge_ = false;
}

void RobotOsgCadFeaturePickController::rebuildHighlightGeometry(
    const osg::Matrixd& shapeToWorld,
    const TopoDS_Shape& shape,
    int featureIndex,
    bool highlightEdge)
{
    if (highlightGeode_ && overlayRoot_)
    {
        overlayRoot_->removeChild(highlightGeode_.get());
        highlightGeode_ = nullptr;
    }

    highlightGeode_ = new osg::Geode;
    highlightGeode_->setName("RobotCadPickHighlight");
    osg::StateSet* stateSet = highlightGeode_->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

    if (highlightEdge)
    {
        const TopoDS_Edge edge = RobotOcctEdgePicker::edgeByIndex(shape, featureIndex);
        if (edge.IsNull())
        {
            highlightGeode_ = nullptr;
            return;
        }

        std::vector<RobotOcctEdgeSample> samples;
        std::string errorMessage;
        if (!RobotOcctEdgeDiscretizer::discretize(edge, 2.0, samples, errorMessage) || samples.size() < 2)
        {
            highlightGeode_ = nullptr;
            return;
        }

        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        vertices->reserve(samples.size());
        for (const RobotOcctEdgeSample& sample : samples)
        {
            vertices->push_back(transformPoint(shapeToWorld, sample.point));
        }
        geometry->setVertexArray(vertices.get());
        geometry->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINE_STRIP, 0, vertices->size()));
        osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
        colors->push_back(osg::Vec4(1.0f, 0.85f, 0.1f, 1.0f));
        geometry->setColorArray(colors.get(), osg::Array::BIND_OVERALL);
        stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF);
        highlightGeode_->addDrawable(geometry.get());
    }
    else
    {
        const TopoDS_Face face = RobotOcctFacePicker::faceByIndex(shape, featureIndex);
        if (face.IsNull())
        {
            highlightGeode_ = nullptr;
            return;
        }

        std::vector<gp_Pnt> shapeVertices;
        std::vector<uint32_t> indices;
        if (!RobotOcctFaceHighlightMesh::buildMesh(face, shapeVertices, indices) || indices.empty())
        {
            highlightGeode_ = nullptr;
            return;
        }

        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        vertices->reserve(shapeVertices.size());
        for (const gp_Pnt& point : shapeVertices)
        {
            vertices->push_back(transformPoint(shapeToWorld, point));
        }
        geometry->setVertexArray(vertices.get());

        osg::ref_ptr<osg::DrawElementsUInt> triangles =
            new osg::DrawElementsUInt(osg::PrimitiveSet::TRIANGLES);
        triangles->reserve(indices.size());
        for (uint32_t index : indices)
        {
            triangles->push_back(index);
        }
        geometry->addPrimitiveSet(triangles.get());

        osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
        colors->push_back(osg::Vec4(1.0f, 0.6f, 0.0f, 0.35f));
        geometry->setColorArray(colors.get(), osg::Array::BIND_OVERALL);

        stateSet->setMode(GL_BLEND, osg::StateAttribute::ON);
        stateSet->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
        stateSet->setAttributeAndModes(new osg::BlendFunc(
            osg::BlendFunc::SRC_ALPHA,
            osg::BlendFunc::ONE_MINUS_SRC_ALPHA));
        stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::ON);
        highlightGeode_->addDrawable(geometry.get());
    }

    if (overlayRoot_ && highlightGeode_->getNumDrawables() > 0)
    {
        overlayRoot_->addChild(highlightGeode_.get());
    }
    else
    {
        highlightGeode_ = nullptr;
    }
}

void RobotOsgCadFeaturePickController::updateHighlight(int x, int y, int widgetHeight)
{
    RobotOsgModelSurfaceHit hit;
    QString modelId;
    osg::Matrixd shapeToWorld;
    if (!resolveCadSurfaceHit(x, y, widgetHeight, hit, modelId, shapeToWorld))
    {
        clearHighlight();
        return;
    }

    const RobotOcctEditableSolid* solid =
        solidStore_ ? solidStore_->findSolid(modelId.toStdString()) : nullptr;
    if (!solid || !solid->isValid())
    {
        clearHighlight();
        return;
    }

    const gp_Pnt shapePoint = shapePointFromSurfaceHit(shapeToWorld, hit);
    const double pickTolerance = 5.0;
    const bool highlightEdge = pickMode_ == PickMode::Edge;
    const int featureIndex = highlightEdge
        ? RobotOcctEdgePicker::pickEdgeNearPoint(solid->shape(), shapePoint, pickTolerance)
        : RobotOcctFacePicker::pickFaceNearPoint(solid->shape(), shapePoint, pickTolerance);

    if (featureIndex <= 0)
    {
        clearHighlight();
        return;
    }

    if (modelId == lastHighlightModelId_ &&
        featureIndex == lastHighlightFeatureIndex_ &&
        highlightEdge == lastHighlightEdge_)
    {
        return;
    }

    rebuildHighlightGeometry(shapeToWorld, solid->shape(), featureIndex, highlightEdge);
    lastHighlightModelId_ = modelId;
    lastHighlightFeatureIndex_ = featureIndex;
    lastHighlightEdge_ = highlightEdge;
}

bool RobotOsgCadFeaturePickController::handleMousePress(
    int x,
    int y,
    int /*widgetWidth*/,
    int widgetHeight)
{
    if (pickMode_ == PickMode::Idle)
    {
        return false;
    }

    RobotOsgModelSurfaceHit hit;
    QString modelId;
    osg::Matrixd shapeToWorld;
    if (!resolveCadSurfaceHit(x, y, widgetHeight, hit, modelId, shapeToWorld))
    {
        clearHighlight();
        return false;
    }

    const RobotOcctEditableSolid* solid =
        solidStore_ ? solidStore_->findSolid(modelId.toStdString()) : nullptr;
    if (!solid || !solid->isValid())
    {
        clearHighlight();
        return false;
    }

    const gp_Pnt shapePoint = shapePointFromSurfaceHit(shapeToWorld, hit);
    const double pickTolerance = 5.0;

    if (pickMode_ == PickMode::Edge)
    {
        const int edgeIndex = RobotOcctEdgePicker::pickEdgeNearPoint(
            solid->shape(),
            shapePoint,
            pickTolerance);
        if (edgeIndex <= 0)
        {
            clearHighlight();
            return false;
        }
        Q_EMIT cadEdgeFeaturePicked(modelId, edgeIndex);
        return true;
    }

    const int faceIndex = RobotOcctFacePicker::pickFaceNearPoint(
        solid->shape(),
        shapePoint,
        pickTolerance);
    if (faceIndex <= 0)
    {
        clearHighlight();
        return false;
    }
    Q_EMIT cadFaceFeaturePicked(modelId, faceIndex);
    return true;
}

bool RobotOsgCadFeaturePickController::handleMouseMove(
    int x,
    int y,
    int /*widgetWidth*/,
    int widgetHeight)
{
    if (pickMode_ == PickMode::Idle)
    {
        return false;
    }

    updateHighlight(x, y, widgetHeight);
    return true;
}
