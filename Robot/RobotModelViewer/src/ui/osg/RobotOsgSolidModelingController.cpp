#include "ui/osg/RobotOsgSolidModelingController.h"

#include "ui/osg/RobotOsgViewProjection.h"

#include "part/RobotOcctEdgePicker.h"
#include "part/RobotOcctVertexPicker.h"
#include "solid/RobotOcctSolidStore.h"

#include <osg/Geode>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/MatrixTransform>
#include <osg/Matrixd>
#include <osg/StateSet>
#include <osgViewer/Viewer>

#include <gp_Vec.hxx>

#include <cmath>

namespace
{
    constexpr double kEndpointSnapWorldDistance = 8.0;

    osg::Vec3d worldFromSketchUv(const gp_Ax3& plane, double u, double v)
    {
        const gp_Pnt origin = plane.Location();
        const gp_Vec offset =
            gp_Vec(plane.XDirection()) * u +
            gp_Vec(plane.YDirection()) * v;
        const gp_Pnt world = origin.Translated(offset);
        return osg::Vec3d(world.X(), world.Y(), world.Z());
    }

    gp_Pnt shapePointFromSketchUv(const gp_Ax3& shapePlane, double u, double v)
    {
        const gp_Pnt origin = shapePlane.Location();
        const gp_Vec offset =
            gp_Vec(shapePlane.XDirection()) * u +
            gp_Vec(shapePlane.YDirection()) * v;
        return origin.Translated(offset);
    }

    osg::Vec3d transformPoint(const osg::Matrixd& matrix, const gp_Pnt& point)
    {
        const osg::Vec3d local(point.X(), point.Y(), point.Z());
        return local * matrix;
    }

    osg::Vec3d overlayWorldFromSketchUv(
        const gp_Ax3& shapePlane,
        const osg::Matrixd& shapeToWorld,
        double u,
        double v)
    {
        return transformPoint(shapeToWorld, shapePointFromSketchUv(shapePlane, u, v));
    }

    void sketchUvFromWorld(const gp_Ax3& plane, const osg::Vec3d& world, double& outU, double& outV)
    {
        const gp_Pnt origin = plane.Location();
        const gp_Vec delta(
            world.x() - origin.X(),
            world.y() - origin.Y(),
            world.z() - origin.Z());
        outU = delta.Dot(gp_Vec(plane.XDirection()));
        outV = delta.Dot(gp_Vec(plane.YDirection()));
    }

    gp_Pnt toGpPnt(const osg::Vec3d& point)
    {
        return gp_Pnt(point.x(), point.y(), point.z());
    }

    gp_Vec toGpVec(const osg::Vec3d& normal)
    {
        return gp_Vec(normal.x(), normal.y(), normal.z());
    }

    gp_Pnt transformPointToShape(const osg::Matrixd& shapeToWorld, const osg::Vec3d& worldPoint)
    {
        const osg::Matrixd worldToShape = osg::Matrixd::inverse(shapeToWorld);
        const osg::Vec3d shapePoint = worldPoint * worldToShape;
        return gp_Pnt(shapePoint.x(), shapePoint.y(), shapePoint.z());
    }

    gp_Vec transformDirectionToShape(const osg::Matrixd& shapeToWorld, const osg::Vec3d& worldDirection)
    {
        osg::Matrixd worldToShape = osg::Matrixd::inverse(shapeToWorld);
        worldToShape.setTrans(0.0, 0.0, 0.0);
        osg::Vec3d shapeDirection = osg::Matrixd::transform3x3(worldToShape, worldDirection);
        const double length = shapeDirection.length();
        if (length > 1.0e-12)
        {
            shapeDirection /= length;
        }
        return gp_Vec(shapeDirection.x(), shapeDirection.y(), shapeDirection.z());
    }

    osg::Vec3d transformDirection(const osg::Matrixd& matrix, const gp_Dir& direction)
    {
        osg::Matrixd rotationMatrix = matrix;
        rotationMatrix.setTrans(0.0, 0.0, 0.0);
        const osg::Vec3d local(direction.X(), direction.Y(), direction.Z());
        osg::Vec3d world = osg::Matrixd::transform3x3(rotationMatrix, local);
        const double length = world.length();
        if (length > 1.0e-12)
        {
            world /= length;
        }
        return world;
    }

    gp_Ax3 worldPlacementFromShape(const gp_Ax3& shapePlacement, const osg::Matrixd& shapeToWorld)
    {
        const osg::Vec3d worldOrigin = transformPoint(shapeToWorld, shapePlacement.Location());
        const osg::Vec3d worldNormal = transformDirection(shapeToWorld, shapePlacement.Direction());
        const osg::Vec3d worldX = transformDirection(shapeToWorld, shapePlacement.XDirection());
        return gp_Ax3(
            gp_Pnt(worldOrigin.x(), worldOrigin.y(), worldOrigin.z()),
            gp_Dir(worldNormal.x(), worldNormal.y(), worldNormal.z()),
            gp_Dir(worldX.x(), worldX.y(), worldX.z()));
    }

    void sketchUvFromShapePoint(
        const gp_Ax3& shapePlane,
        const gp_Pnt& shapePoint,
        double& outU,
        double& outV)
    {
        const gp_Vec delta(
            gp_Vec(shapePlane.Location(), shapePoint));
        outU = delta.Dot(gp_Vec(shapePlane.XDirection()));
        outV = delta.Dot(gp_Vec(shapePlane.YDirection()));
    }

    bool computeArcThroughThreePoints(
        const QPointF& start,
        const QPointF& end,
        const QPointF& through,
        QPointF& outCenter,
        double& outRadius,
        double& outStartAngle,
        double& outEndAngle)
    {
        const double ax = start.x();
        const double ay = start.y();
        const double bx = end.x();
        const double by = end.y();
        const double cx = through.x();
        const double cy = through.y();

        const double denominator =
            2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
        if (std::abs(denominator) < 1.0e-9)
        {
            return false;
        }

        const double ax2Ay2 = ax * ax + ay * ay;
        const double bx2By2 = bx * bx + by * by;
        const double cx2Cy2 = cx * cx + cy * cy;
        const double centerX =
            (ax2Ay2 * (by - cy) + bx2By2 * (cy - ay) + cx2Cy2 * (ay - by)) / denominator;
        const double centerY =
            (ax2Ay2 * (cx - bx) + bx2By2 * (ax - cx) + cx2Cy2 * (bx - ax)) / denominator;

        outCenter = QPointF(centerX, centerY);
        outRadius = std::hypot(ax - centerX, ay - centerY);

        outStartAngle = std::atan2(ay - centerY, ax - centerX);
        const double throughAngle = std::atan2(cy - centerY, cx - centerX);
        outEndAngle = std::atan2(by - centerY, bx - centerX);

        auto normalizeAngle = [](double angle) {
            while (angle <= -3.14159265358979323846)
            {
                angle += 2.0 * 3.14159265358979323846;
            }
            while (angle > 3.14159265358979323846)
            {
                angle -= 2.0 * 3.14159265358979323846;
            }
            return angle;
        };

        const double startNorm = normalizeAngle(outStartAngle);
        const double throughNorm = normalizeAngle(throughAngle);
        const double endNorm = normalizeAngle(outEndAngle);

        const auto isBetweenCcw = [](double startAngle, double midAngle, double endAngle) {
            if (startAngle <= endAngle)
            {
                return midAngle >= startAngle && midAngle <= endAngle;
            }
            return midAngle >= startAngle || midAngle <= endAngle;
        };

        if (!isBetweenCcw(startNorm, throughNorm, endNorm))
        {
            std::swap(outStartAngle, outEndAngle);
        }

        return outRadius > 1.0e-6;
    }

    bool pickVertexOnModel(
        const RobotOcctSolidStore* solidStore,
        const QString& targetModelId,
        const RobotOsgModelSurfacePicker& surfacePicker,
        const osg::Matrixd& shapeToWorld,
        int x,
        int y,
        int widgetHeight,
        gp_Pnt& outPoint,
        QString& outError)
    {
        if (targetModelId.isEmpty())
        {
            outError = QStringLiteral("请先选择目标模型");
            return false;
        }

        const RobotOcctEditableSolid* solid =
            solidStore ? solidStore->findSolid(targetModelId.toStdString()) : nullptr;
        if (!solid || !solid->isValid())
        {
            outError = QStringLiteral("目标模型没有可编辑实体");
            return false;
        }

        const RobotOsgModelSurfaceHit hit =
            surfacePicker.pickModelSurface(targetModelId, x, y, widgetHeight);
        if (!hit.valid)
        {
            outError = QStringLiteral("未拾取到顶点附近区域，请重试");
            return false;
        }

        const gp_Pnt shapePoint = transformPointToShape(shapeToWorld, hit.worldPoint);
        const double pickTolerance = 12.0;
        const int vertexIndex = RobotOcctVertexPicker::pickVertexNearPoint(
            solid->shape(),
            shapePoint,
            pickTolerance);
        if (vertexIndex <= 0)
        {
            outError = QStringLiteral("未找到附近顶点，请靠近顶点点击");
            return false;
        }

        outPoint = RobotOcctVertexPicker::vertexPointByIndex(solid->shape(), vertexIndex);
        return true;
    }
}

RobotOsgSolidModelingController::RobotOsgSolidModelingController(QObject* parent)
    : QObject(parent)
{
    sketchPlane_ = gp_Ax3(
        gp_Pnt(0.0, 0.0, 0.0),
        gp_Dir(0.0, 1.0, 0.0),
        gp_Dir(1.0, 0.0, 0.0));
}

void RobotOsgSolidModelingController::setViewer(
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

void RobotOsgSolidModelingController::setTargetModelId(const QString& modelId)
{
    targetModelId_ = modelId;
}

void RobotOsgSolidModelingController::setModelShapeToWorldMatrix(const osg::Matrixd& matrix)
{
    modelShapeToWorld_ = matrix;
    rebuildSketchOverlayGeometry();
}

void RobotOsgSolidModelingController::setInteractionMode(InteractionMode mode)
{
    mode_ = mode;
    drawing_ = false;
    threePointStep_ = 0;
    arcStep_ = 0;
    previewWorldSegments_.clear();
    rebuildSketchOverlayGeometry();
}

void RobotOsgSolidModelingController::setSketchTool(SketchTool tool)
{
    sketchTool_ = tool;
    drawing_ = false;
    arcStep_ = 0;
    previewWorldSegments_.clear();
    rebuildSketchOverlayGeometry();
}

void RobotOsgSolidModelingController::setSketchPlane(const gp_Ax3& plane)
{
    sketchPlane_ = plane;
    rebuildSketchOverlayGeometry();
}

void RobotOsgSolidModelingController::syncSketchOverlay(
    const QList<QPair<QPointF, QPointF>>& lines,
    const QList<QPair<QPointF, QPointF>>& rectangles,
    const QList<QPair<QPointF, double>>& circles,
    const QList<RobotOsgSketchArc3Points>& arcs)
{
    overlayLines_ = lines;
    overlayRectangles_ = rectangles;
    overlayCircles_ = circles;
    overlayArcs_ = arcs;
    rebuildSketchOverlayGeometry();
}

QList<QPair<QPointF, QPointF>> RobotOsgSolidModelingController::tessellateArcsToLines(
    const QList<RobotOsgSketchArc3Points>& arcs,
    int segmentsPerArc)
{
    QList<QPair<QPointF, QPointF>> lines;
    for (const RobotOsgSketchArc3Points& arc : arcs)
    {
        QPointF center;
        double radius = 0.0;
        double startAngle = 0.0;
        double endAngle = 0.0;
        if (!computeArcThroughThreePoints(
                arc.start,
                arc.end,
                arc.through,
                center,
                radius,
                startAngle,
                endAngle))
        {
            continue;
        }

        const int segments = std::max(segmentsPerArc, 8);
        double previousU = center.x() + radius * std::cos(startAngle);
        double previousV = center.y() + radius * std::sin(startAngle);
        for (int segment = 1; segment <= segments; ++segment)
        {
            const double t = static_cast<double>(segment) / segments;
            const double angle = startAngle + (endAngle - startAngle) * t;
            const double currentU = center.x() + radius * std::cos(angle);
            const double currentV = center.y() + radius * std::sin(angle);
            lines.append({QPointF(previousU, previousV), QPointF(currentU, currentV)});
            previousU = currentU;
            previousV = currentV;
        }
    }
    return lines;
}

void RobotOsgSolidModelingController::clearOverlay()
{
    if (sketchOverlayGeode_ && overlayRoot_)
    {
        overlayRoot_->removeChild(sketchOverlayGeode_.get());
        sketchOverlayGeode_ = nullptr;
    }
}

void RobotOsgSolidModelingController::addOverlayLine(const osg::Vec3d& a, const osg::Vec3d& b)
{
    if (!sketchOverlayGeode_)
    {
        sketchOverlayGeode_ = new osg::Geode;
        sketchOverlayGeode_->setName("RobotSketchOverlay");
        osg::StateSet* stateSet = sketchOverlayGeode_->getOrCreateStateSet();
        stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF);
        if (overlayRoot_)
        {
            overlayRoot_->addChild(sketchOverlayGeode_.get());
        }
    }

    osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    vertices->push_back(a);
    vertices->push_back(b);
    geometry->setVertexArray(vertices.get());
    geometry->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINES, 0, 2));
    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
    colors->push_back(osg::Vec4(0.1f, 0.85f, 1.0f, 1.0f));
    geometry->setColorArray(colors.get(), osg::Array::BIND_OVERALL);
    sketchOverlayGeode_->addDrawable(geometry.get());
}

void RobotOsgSolidModelingController::appendArcPreviewSegments(
    const QPointF& start,
    const QPointF& end,
    const QPointF& through)
{
    const QList<QPair<QPointF, QPointF>> arcLines =
        tessellateArcsToLines({{start, end, through}}, 32);
    for (const auto& line : arcLines)
    {
        previewWorldSegments_.append({
            overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, line.first.x(), line.first.y()),
            overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, line.second.x(), line.second.y())});
    }
}

void RobotOsgSolidModelingController::rebuildSketchOverlayGeometry()
{
    clearOverlay();

    auto drawUvLine = [this](double u1, double v1, double u2, double v2) {
        addOverlayLine(
            overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, u1, v1),
            overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, u2, v2));
    };

    for (const auto& line : overlayLines_)
    {
        drawUvLine(line.first.x(), line.first.y(), line.second.x(), line.second.y());
    }
    for (const auto& rect : overlayRectangles_)
    {
        const double minX = std::min(rect.first.x(), rect.second.x());
        const double maxX = std::max(rect.first.x(), rect.second.x());
        const double minY = std::min(rect.first.y(), rect.second.y());
        const double maxY = std::max(rect.first.y(), rect.second.y());
        drawUvLine(minX, minY, maxX, minY);
        drawUvLine(maxX, minY, maxX, maxY);
        drawUvLine(maxX, maxY, minX, maxY);
        drawUvLine(minX, maxY, minX, minY);
    }
    for (const auto& circle : overlayCircles_)
    {
        const double cx = circle.first.x();
        const double cy = circle.first.y();
        const double radius = circle.second;
        const int segments = 48;
        for (int segment = 0; segment < segments; ++segment)
        {
            const double a0 = (2.0 * 3.14159265358979323846 * segment) / segments;
            const double a1 = (2.0 * 3.14159265358979323846 * (segment + 1)) / segments;
            drawUvLine(
                cx + radius * std::cos(a0),
                cy + radius * std::sin(a0),
                cx + radius * std::cos(a1),
                cy + radius * std::sin(a1));
        }
    }
    for (const RobotOsgSketchArc3Points& arc : overlayArcs_)
    {
        const QList<QPair<QPointF, QPointF>> arcLines = tessellateArcsToLines({arc}, 32);
        for (const auto& line : arcLines)
        {
            drawUvLine(line.first.x(), line.first.y(), line.second.x(), line.second.y());
        }
    }

    for (const auto& segment : previewWorldSegments_)
    {
        addOverlayLine(segment.first, segment.second);
    }
}

void RobotOsgSolidModelingController::snapSketchUv(double& u, double& v) const
{
    const osg::Vec3d queryWorld =
        overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, u, v);
    double bestDistance = kEndpointSnapWorldDistance;
    double bestU = u;
    double bestV = v;

    auto trySnapPoint = [&](double candidateU, double candidateV) {
        const osg::Vec3d candidateWorld =
            overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, candidateU, candidateV);
        const double dx = candidateWorld.x() - queryWorld.x();
        const double dy = candidateWorld.y() - queryWorld.y();
        const double dz = candidateWorld.z() - queryWorld.z();
        const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (distance <= bestDistance)
        {
            bestDistance = distance;
            bestU = candidateU;
            bestV = candidateV;
        }
    };

    for (const auto& line : overlayLines_)
    {
        trySnapPoint(line.first.x(), line.first.y());
        trySnapPoint(line.second.x(), line.second.y());
    }
    for (const RobotOsgSketchArc3Points& arc : overlayArcs_)
    {
        trySnapPoint(arc.start.x(), arc.start.y());
        trySnapPoint(arc.end.x(), arc.end.y());
    }

    u = bestU;
    v = bestV;
}

bool RobotOsgSolidModelingController::pickWorldPointOnSketchPlane(
    int x,
    int y,
    int widgetHeight,
    osg::Vec3d& outWorld) const
{
    if (!viewer_ || !viewer_->getCamera())
    {
        return false;
    }

    RobotOsgWorldRay ray;
    const float windowY = static_cast<float>(std::max(widgetHeight - y - 1, 0));
    if (!computeWindowRay(viewer_->getCamera(), static_cast<float>(x), windowY, ray))
    {
        return false;
    }

    const gp_Ax3 worldPlacement = worldPlacementFromShape(sketchPlane_, modelShapeToWorld_);
    const osg::Vec3d planeOrigin(
        worldPlacement.Location().X(),
        worldPlacement.Location().Y(),
        worldPlacement.Location().Z());
    const osg::Vec3d planeNormal(
        worldPlacement.Direction().X(),
        worldPlacement.Direction().Y(),
        worldPlacement.Direction().Z());

    if (!intersectRayPlane(ray, planeOrigin, planeNormal, outWorld))
    {
        return false;
    }
    return true;
}

bool RobotOsgSolidModelingController::pickSketchUv(
    int x,
    int y,
    int widgetHeight,
    double& outU,
    double& outV) const
{
    osg::Vec3d world;
    if (!pickWorldPointOnSketchPlane(x, y, widgetHeight, world))
    {
        return false;
    }
    const gp_Pnt shapePoint = transformPointToShape(modelShapeToWorld_, world);
    sketchUvFromShapePoint(sketchPlane_, shapePoint, outU, outV);
    snapSketchUv(outU, outV);
    return true;
}

bool RobotOsgSolidModelingController::handleMousePress(
    int x,
    int y,
    int /*widgetWidth*/,
    int widgetHeight)
{
    switch (mode_)
    {
    case InteractionMode::ViewportSketch:
    {
        if (sketchTool_ == SketchTool::Arc)
        {
            double u = 0.0;
            double v = 0.0;
            if (!pickSketchUv(x, y, widgetHeight, u, v))
            {
                return false;
            }

            if (arcStep_ == 0)
            {
                arcStartUv_ = QPointF(u, v);
                arcStep_ = 1;
                Q_EMIT statusMessage(tr("已选圆弧起点，请选择终点"));
                return true;
            }
            if (arcStep_ == 1)
            {
                arcEndUv_ = QPointF(u, v);
                arcStep_ = 2;
                Q_EMIT statusMessage(tr("已选圆弧终点，请选择弧上点"));
                return true;
            }

            overlayArcs_.append({arcStartUv_, arcEndUv_, QPointF(u, v)});
            arcStep_ = 0;
            previewWorldSegments_.clear();
            rebuildSketchOverlayGeometry();
            Q_EMIT viewportSketchEntityAdded();
            Q_EMIT statusMessage(tr("圆弧已添加"));
            return true;
        }

        osg::Vec3d world;
        if (!pickWorldPointOnSketchPlane(x, y, widgetHeight, world))
        {
            return false;
        }
        double u = 0.0;
        double v = 0.0;
        const gp_Pnt shapePoint = transformPointToShape(modelShapeToWorld_, world);
        sketchUvFromShapePoint(sketchPlane_, shapePoint, u, v);
        snapSketchUv(u, v);
        drawStartWorld_ = overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, u, v);
        drawing_ = true;
        return true;
    }
    case InteractionMode::FacePick:
    {
        if (targetModelId_.isEmpty())
        {
            Q_EMIT statusMessage(tr("请先选择目标模型"));
            return false;
        }
        const RobotOsgModelSurfaceHit hit =
            surfacePicker_.pickModelSurface(targetModelId_, x, y, widgetHeight);
        if (!hit.valid)
        {
            Q_EMIT statusMessage(tr("未拾取到面，请重试"));
            return false;
        }
        Q_EMIT facePlanePicked(
            transformPointToShape(modelShapeToWorld_, hit.worldPoint),
            transformDirectionToShape(modelShapeToWorld_, hit.worldNormal));
        return true;
    }
    case InteractionMode::ThreePointPlane:
    {
        if (targetModelId_.isEmpty())
        {
            Q_EMIT statusMessage(tr("请先选择目标模型"));
            return false;
        }
        const RobotOsgModelSurfaceHit hit =
            surfacePicker_.pickModelSurface(targetModelId_, x, y, widgetHeight);
        if (!hit.valid)
        {
            Q_EMIT statusMessage(tr("未拾取到点，请重试"));
            return false;
        }
        const gp_Pnt point = transformPointToShape(modelShapeToWorld_, hit.worldPoint);
        if (threePointStep_ == 0)
        {
            threePointP1_ = point;
            threePointStep_ = 1;
            Q_EMIT statusMessage(tr("已选第 1 点，请选择第 2 点"));
        }
        else if (threePointStep_ == 1)
        {
            threePointP2_ = point;
            threePointStep_ = 2;
            Q_EMIT statusMessage(tr("已选第 2 点，请选择第 3 点"));
        }
        else
        {
            Q_EMIT threePointPlanePicked(threePointP1_, threePointP2_, point);
            threePointStep_ = 0;
        }
        return true;
    }
    case InteractionMode::VertexPick:
    {
        gp_Pnt point;
        QString errorMessage;
        if (!pickVertexOnModel(
                solidStore_,
                targetModelId_,
                surfacePicker_,
                modelShapeToWorld_,
                x,
                y,
                widgetHeight,
                point,
                errorMessage))
        {
            Q_EMIT statusMessage(errorMessage);
            return false;
        }

        if (threePointStep_ == 0)
        {
            threePointP1_ = point;
            threePointStep_ = 1;
            Q_EMIT statusMessage(tr("已选第 1 个顶点，请选择第 2 个顶点"));
        }
        else if (threePointStep_ == 1)
        {
            threePointP2_ = point;
            threePointStep_ = 2;
            Q_EMIT statusMessage(tr("已选第 2 个顶点，请选择第 3 个顶点"));
        }
        else
        {
            Q_EMIT threePointPlanePicked(threePointP1_, threePointP2_, point);
            threePointStep_ = 0;
            Q_EMIT statusMessage(tr("草图平面已由 3 个顶点定义"));
        }
        return true;
    }
    case InteractionMode::EdgePick:
    {
        if (targetModelId_.isEmpty())
        {
            Q_EMIT statusMessage(tr("请先选择目标模型"));
            return false;
        }
        const RobotOcctEditableSolid* solid =
            solidStore_ ? solidStore_->findSolid(targetModelId_.toStdString()) : nullptr;
        if (!solid || !solid->isValid())
        {
            Q_EMIT statusMessage(tr("目标模型没有可编辑实体"));
            return false;
        }
        const RobotOsgModelSurfaceHit hit =
            surfacePicker_.pickModelSurface(targetModelId_, x, y, widgetHeight);
        if (!hit.valid)
        {
            Q_EMIT statusMessage(tr("未拾取到边附近区域，请重试"));
            return false;
        }
        const gp_Pnt shapePoint = transformPointToShape(modelShapeToWorld_, hit.worldPoint);
        const double pickTolerance = 5.0;
        const int edgeIndex = RobotOcctEdgePicker::pickEdgeNearPoint(
            solid->shape(),
            shapePoint,
            pickTolerance);
        if (edgeIndex <= 0)
        {
            Q_EMIT statusMessage(tr("未找到附近边，请靠近边线点击"));
            return false;
        }
        Q_EMIT edgeIndexPicked(edgeIndex);
        return true;
    }
    default:
        break;
    }
    return false;
}

bool RobotOsgSolidModelingController::handleMouseMove(
    int x,
    int y,
    int /*widgetWidth*/,
    int widgetHeight)
{
    if (mode_ != InteractionMode::ViewportSketch)
    {
        return false;
    }

    previewWorldSegments_.clear();

    if (sketchTool_ == SketchTool::Arc && arcStep_ > 0)
    {
        double u = 0.0;
        double v = 0.0;
        if (!pickSketchUv(x, y, widgetHeight, u, v))
        {
            rebuildSketchOverlayGeometry();
            return false;
        }

        if (arcStep_ == 1)
        {
            previewWorldSegments_.append({
                overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, arcStartUv_.x(), arcStartUv_.y()),
                overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, u, v)});
        }
        else
        {
            appendArcPreviewSegments(arcStartUv_, arcEndUv_, QPointF(u, v));
        }

        rebuildSketchOverlayGeometry();
        return true;
    }

    if (!drawing_)
    {
        return false;
    }

    osg::Vec3d currentWorld;
    if (!pickWorldPointOnSketchPlane(x, y, widgetHeight, currentWorld))
    {
        return false;
    }

    double u = 0.0;
    double v = 0.0;
    const gp_Pnt shapePoint = transformPointToShape(modelShapeToWorld_, currentWorld);
    sketchUvFromShapePoint(sketchPlane_, shapePoint, u, v);
    snapSketchUv(u, v);
    currentWorld = overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, u, v);

    if (sketchTool_ == SketchTool::Rectangle || sketchTool_ == SketchTool::Circle)
    {
        double startU = 0.0;
        double startV = 0.0;
        const gp_Pnt shapeStart = transformPointToShape(modelShapeToWorld_, drawStartWorld_);
        sketchUvFromShapePoint(sketchPlane_, shapeStart, startU, startV);
        const double minX = std::min(startU, u);
        const double maxX = std::max(startU, u);
        const double minY = std::min(startV, v);
        const double maxY = std::max(startV, v);
        previewWorldSegments_.append({drawStartWorld_, overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, maxX, minY)});
        previewWorldSegments_.append({overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, maxX, minY), overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, maxX, maxY)});
        previewWorldSegments_.append({overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, maxX, maxY), overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, minX, maxY)});
        previewWorldSegments_.append({overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, minX, maxY), overlayWorldFromSketchUv(sketchPlane_, modelShapeToWorld_, minX, minY)});
    }
    else
    {
        previewWorldSegments_.append({drawStartWorld_, currentWorld});
    }

    rebuildSketchOverlayGeometry();
    return true;
}

bool RobotOsgSolidModelingController::handleMouseRelease(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    if (mode_ != InteractionMode::ViewportSketch || !drawing_ || sketchTool_ == SketchTool::Arc)
    {
        return false;
    }

    drawing_ = false;
    double u1 = 0.0;
    double v1 = 0.0;
    double u2 = 0.0;
    double v2 = 0.0;
    const gp_Pnt shapeStart = transformPointToShape(modelShapeToWorld_, drawStartWorld_);
    sketchUvFromShapePoint(sketchPlane_, shapeStart, u1, v1);
    if (!pickSketchUv(x, y, widgetHeight, u2, v2))
    {
        previewWorldSegments_.clear();
        rebuildSketchOverlayGeometry();
        return false;
    }

    if (sketchTool_ == SketchTool::Line)
    {
        overlayLines_.append({QPointF(u1, v1), QPointF(u2, v2)});
    }
    else if (sketchTool_ == SketchTool::Rectangle)
    {
        overlayRectangles_.append({QPointF(u1, v1), QPointF(u2, v2)});
    }
    else if (sketchTool_ == SketchTool::Circle)
    {
        const double radius = std::hypot(u2 - u1, v2 - v1);
        if (radius > 1.0e-6)
        {
            overlayCircles_.append({QPointF(u1, v1), radius});
        }
    }

    previewWorldSegments_.clear();
    rebuildSketchOverlayGeometry();
    Q_EMIT viewportSketchEntityAdded();
    Q_UNUSED(widgetWidth);
    return true;
}
