#ifndef _ROBOTVIEW_OSG_CAD_FEATURE_PICK_CONTROLLER_H_
#define _ROBOTVIEW_OSG_CAD_FEATURE_PICK_CONTROLLER_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelSurfacePicker.h"

#include <QObject>
#include <QString>

#include <osg/Geode>
#include <osg/Matrixd>
#include <osg/ref_ptr>
#include <osg/Group>

#include <TopoDS_Shape.hxx>

namespace osgViewer
{
class Viewer;
}

class RobotOcctSolidStore;

class ROBOTMODELVIEWER_API RobotOsgCadFeaturePickController : public QObject
{
    Q_OBJECT

public:
    enum class PickMode
    {
        Idle = 0,
        Edge,
        Face
    };

    explicit RobotOsgCadFeaturePickController(QObject* parent = nullptr);

    void setViewer(osgViewer::Viewer* viewer, osg::Group* contentRoot, osg::Group* overlayRoot);
    void setSolidStore(RobotOcctSolidStore* store) { solidStore_ = store; }
    void setTargetModelId(const QString& modelId);
    void setModelShapeToWorldMatrix(const osg::Matrixd& matrix);
    void setPickMode(PickMode mode);
    PickMode pickMode() const { return pickMode_; }

    bool handleMousePress(int x, int y, int widgetWidth, int widgetHeight);
    bool handleMouseMove(int x, int y, int widgetWidth, int widgetHeight);

signals:
    void cadEdgeFeaturePicked(const QString& modelId, int edgeIndex);
    void cadFaceFeaturePicked(const QString& modelId, int faceIndex);

private:
    bool resolveCadSurfaceHit(
        int x,
        int y,
        int widgetHeight,
        RobotOsgModelSurfaceHit& hit,
        QString& modelId,
        osg::Matrixd& shapeToWorld) const;
    void clearHighlight();
    void rebuildHighlightGeometry(
        const osg::Matrixd& shapeToWorld,
        const TopoDS_Shape& shape,
        int featureIndex,
        bool highlightEdge);
    void updateHighlight(int x, int y, int widgetHeight);

    osgViewer::Viewer* viewer_ = nullptr;
    osg::Group* contentRoot_ = nullptr;
    osg::Group* overlayRoot_ = nullptr;
    RobotOcctSolidStore* solidStore_ = nullptr;
    RobotOsgModelSurfacePicker surfacePicker_;
    QString targetModelId_;
    osg::Matrixd modelShapeToWorld_;
    PickMode pickMode_ = PickMode::Idle;
    osg::ref_ptr<osg::Geode> highlightGeode_;
    QString lastHighlightModelId_;
    int lastHighlightFeatureIndex_ = -1;
    bool lastHighlightEdge_ = false;
};

#endif // _ROBOTVIEW_OSG_CAD_FEATURE_PICK_CONTROLLER_H_
