#ifndef _ROBOTVIEW_OSG_SOLID_MODELING_CONTROLLER_H_
#define _ROBOTVIEW_OSG_SOLID_MODELING_CONTROLLER_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelSurfacePicker.h"

#include <QObject>
#include <QPointF>
#include <QString>

#include <osg/Geode>
#include <osg/Matrixd>
#include <osg/ref_ptr>
#include <osg/Vec3d>

#include <gp_Ax3.hxx>
#include <gp_Pnt.hxx>

namespace osgViewer
{
class Viewer;
}

class RobotOcctSolidStore;

struct ROBOTMODELVIEWER_API RobotOsgSketchArc3Points
{
    QPointF start;
    QPointF end;
    QPointF through;
};

class ROBOTMODELVIEWER_API RobotOsgSolidModelingController : public QObject
{
    Q_OBJECT

public:
    enum class InteractionMode
    {
        Idle = 0,
        ViewportSketch,
        FacePick,
        ThreePointPlane,
        EdgePick,
        VertexPick
    };

    enum class SketchTool
    {
        Line = 0,
        Rectangle,
        Circle,
        Arc
    };

    explicit RobotOsgSolidModelingController(QObject* parent = nullptr);

    void setViewer(osgViewer::Viewer* viewer, osg::Group* contentRoot, osg::Group* overlayRoot);
    // 本文档的 CAD 实体库，由所属 canvas 注入。
    void setSolidStore(RobotOcctSolidStore* store) { solidStore_ = store; }
    void setTargetModelId(const QString& modelId);
    void setModelShapeToWorldMatrix(const osg::Matrixd& matrix);
    osg::Matrixd modelShapeToWorldMatrix() const { return modelShapeToWorld_; }
    void setInteractionMode(InteractionMode mode);
    InteractionMode interactionMode() const { return mode_; }

    void setSketchTool(SketchTool tool);
    SketchTool sketchTool() const { return sketchTool_; }

    void setSketchPlane(const gp_Ax3& plane);
    gp_Ax3 sketchPlane() const { return sketchPlane_; }

    void setPendingEdgeIndices(const QList<int>& indices) { pendingEdgeIndices_ = indices; }
    QList<int> pendingEdgeIndices() const { return pendingEdgeIndices_; }
    void clearPendingEdgeIndices() { pendingEdgeIndices_.clear(); }

    void syncSketchOverlay(
        const QList<QPair<QPointF, QPointF>>& lines,
        const QList<QPair<QPointF, QPointF>>& rectangles,
        const QList<QPair<QPointF, double>>& circles,
        const QList<RobotOsgSketchArc3Points>& arcs = {});

    QList<QPair<QPointF, QPointF>> overlayLines() const { return overlayLines_; }
    QList<QPair<QPointF, QPointF>> overlayRectangles() const { return overlayRectangles_; }
    QList<QPair<QPointF, double>> overlayCircles() const { return overlayCircles_; }
    QList<RobotOsgSketchArc3Points> overlayArcs() const { return overlayArcs_; }

    static QList<QPair<QPointF, QPointF>> tessellateArcsToLines(
        const QList<RobotOsgSketchArc3Points>& arcs,
        int segmentsPerArc = 24);

    bool handleMousePress(int x, int y, int widgetWidth, int widgetHeight);
    bool handleMouseMove(int x, int y, int widgetWidth, int widgetHeight);
    bool handleMouseRelease(int x, int y, int widgetWidth, int widgetHeight);

    bool isArcDrawingActive() const
    {
        return mode_ == InteractionMode::ViewportSketch &&
            sketchTool_ == SketchTool::Arc &&
            arcStep_ > 0;
    }

signals:
    void statusMessage(const QString& message);
    void viewportSketchEntityAdded();
    void facePlanePicked(const gp_Pnt& point, const gp_Vec& normal);
    void threePointPlanePicked(const gp_Pnt& p1, const gp_Pnt& p2, const gp_Pnt& p3);
    void edgeIndexPicked(int edgeIndex);

private:
    bool pickSketchUv(int x, int y, int widgetHeight, double& outU, double& outV) const;
    bool pickWorldPointOnSketchPlane(int x, int y, int widgetHeight, osg::Vec3d& outWorld) const;
    void snapSketchUv(double& u, double& v) const;
    void rebuildSketchOverlayGeometry();
    void addOverlayLine(const osg::Vec3d& a, const osg::Vec3d& b);
    void clearOverlay();
    void appendArcPreviewSegments(
        const QPointF& start,
        const QPointF& end,
        const QPointF& through);

    osgViewer::Viewer* viewer_ = nullptr;
    osg::Group* contentRoot_ = nullptr;
    osg::Group* overlayRoot_ = nullptr;
    osg::ref_ptr<osg::Geode> sketchOverlayGeode_;
    RobotOsgModelSurfacePicker surfacePicker_;
    RobotOcctSolidStore* solidStore_ = nullptr;

    QString targetModelId_;
    osg::Matrixd modelShapeToWorld_;
    InteractionMode mode_ = InteractionMode::Idle;
    SketchTool sketchTool_ = SketchTool::Line;
    gp_Ax3 sketchPlane_;

    bool drawing_ = false;
    osg::Vec3d drawStartWorld_;
    QList<int> pendingEdgeIndices_;

    QList<QPair<QPointF, QPointF>> overlayLines_;
    QList<QPair<QPointF, QPointF>> overlayRectangles_;
    QList<QPair<QPointF, double>> overlayCircles_;
    QList<RobotOsgSketchArc3Points> overlayArcs_;
    QList<QPair<osg::Vec3d, osg::Vec3d>> previewWorldSegments_;

    gp_Pnt threePointP1_;
    gp_Pnt threePointP2_;
    int threePointStep_ = 0;

    int arcStep_ = 0;
    QPointF arcStartUv_;
    QPointF arcEndUv_;
};

#endif // _ROBOTVIEW_OSG_SOLID_MODELING_CONTROLLER_H_
