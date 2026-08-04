#ifndef _ROBOTVIEW_OSG_SOLID_MODELING_DIALOG_H_
#define _ROBOTVIEW_OSG_SOLID_MODELING_DIALOG_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelInfo.h"

#include <QDialog>
#include <QList>
#include <QHideEvent>
#include <QShowEvent>

class QComboBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QListWidget;
class QListWidgetItem;
class QPushButton;
class QStackedWidget;
class ROBOTMODELVIEWER_API RobotOsgSketchEditorWidget;
class ROBOTMODELVIEWER_API RobotOcctSketchFeature;
class RobotOcctPartDocumentStore;
class RobotOcctWorkspace;

enum class RobotOcctSketchPlaneKind;

class ROBOTMODELVIEWER_API RobotOsgSolidModelingDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotOsgSolidModelingDialog(QWidget* parent = nullptr);

    // 本文档的 OCCT 工作区，由所属视口在创建对话框时注入。
    void setOcctWorkspace(RobotOcctWorkspace* workspace) { occtWorkspace_ = workspace; }

    void setSceneModels(const QList<RobotOsgModelInfo>& models);

    QString selectedModelId() const;
    QString activePartId() const;
    QString selectedFeatureId() const;
    QList<int> pendingEdgeIndices() const;
    void exportSketchOverlayData(
        QList<QPair<QPointF, QPointF>>& lines,
        QList<QPair<QPointF, QPointF>>& rectangles,
        QList<QPair<QPointF, double>>& circles) const;

public slots:
    void setStatusText(const QString& text);
    void onBlankPartModelCreated(const QString& partId, const QString& modelId);
    void onViewportSketchChanged();
    void applyViewportSketchData(
        const QList<QPair<QPointF, QPointF>>& lines,
        const QList<QPair<QPointF, QPointF>>& rectangles,
        const QList<QPair<QPointF, double>>& circles);
    void onFacePlanePicked(double px, double py, double pz, double nx, double ny, double nz);
    void onThreePointPlanePicked(
        double p1x, double p1y, double p1z,
        double p2x, double p2y, double p2z,
        double p3x, double p3y, double p3z);
    void onEdgeIndexPicked(int edgeIndex);

    void requestVertexSketchPlane();
    void activateViewportSketchTool(int toolIndex);
    void requestExtrudeBoss();
    void requestExtrudeCut();
    void requestApplySketch();

    int pendingViewportSketchTool() const { return pendingViewportSketchTool_; }
    int currentExtrudeDirectionIndex() const;
    void setExtrudeDirectionIndex(int index);

signals:
    void modelingModeActiveChanged(bool active);
    void rebuildRequested(const QString& modelId);
    void frameSketchPlaneRequested(int planeKindIndex);
    void blankPartRequested(const QString& partId);
    void exportPartRequested(const QString& modelId);
    void enterViewportSketchRequested(bool active);
    void enterFacePickRequested(bool active);
    void enterThreePointPlaneRequested(bool active);
    void enterEdgePickRequested(bool active);
    void enterVertexPickRequested(bool active);
    void syncViewportSketchOverlayRequested();
    void frameCustomSketchPlaneRequested(
        double ox, double oy, double oz,
        double nx, double ny, double nz,
        double xx, double xy, double xz);

protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;

private slots:
    void onModelChanged();
    void onFeatureSelectionChanged();
    void onFeatureItemDoubleClicked(QListWidgetItem* item);
    void onNewPart();
    void onAttachImport();
    void onAddSketch();
    void onAddSketchOnFace();
    void onAddSketchThreePoint();
    void onAddExtrudeBoss();
    void onAddExtrudeCut();
    void onAddRevolveBoss();
    void onAddRevolveCut();
    void onAddFillet();
    void onAddChamfer();
    void onRebuild();
    void onExportPart();
    void onDeleteFeature();
    void onMoveFeatureUp();
    void onMoveFeatureDown();
    void onRenameFeature();
    void onEnterViewportSketch();
    void onEnterSketchEdit();
    void onApplySketch();
    void onSketchChanged();
    void onDepthChanged(double value);
    void onFilletRadiusChanged(double value);
    void onChamferDistanceChanged(double value);
    void onRevolveAngleChanged(double value);
    void onToggleSuppress();
    void onPickEdges();
    void onClearPickedEdges();

private:
    void setupUi();
    void ensurePartDocument();
    void refreshFeatureTree();
    void refreshPropertyPanel();
    void syncSketchEditorFromSelection();
    void syncSketchEditorToFeature();
    void syncViewportSketchFromEditor();
    void syncPlaneComboFromSketch(const RobotOcctSketchFeature* sketchFeature);
    RobotOcctSketchFeature* selectedSketchFeature();
    int planeKindComboIndex(RobotOcctSketchPlaneKind kind) const;

    QList<RobotOsgModelInfo> models_;
    QString activePartId_;
    QString linkedModelId_;
    QComboBox* modelCombo_ = nullptr;
    QListWidget* featureTree_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QLabel* edgePickLabel_ = nullptr;
    QStackedWidget* propertyStack_ = nullptr;
    QGroupBox* sketchEditGroup_ = nullptr;
    RobotOsgSketchEditorWidget* sketchEditor_ = nullptr;
    QComboBox* sketchPlaneCombo_ = nullptr;
    QComboBox* extrudeDirectionCombo_ = nullptr;
    QDoubleSpinBox* depthSpin_ = nullptr;
    QDoubleSpinBox* filletSpin_ = nullptr;
    QDoubleSpinBox* chamferSpin_ = nullptr;
    QDoubleSpinBox* revolveAngleSpin_ = nullptr;
    QPushButton* suppressButton_ = nullptr;
    QPushButton* viewportSketchButton_ = nullptr;
    QList<int> pendingEdgeIndices_;
    bool suppressUiUpdates_ = false;
    bool viewportSketchActive_ = false;
    bool pendingAutoViewportSketch_ = false;
    int pendingViewportSketchTool_ = 0;
    bool vertexPickActive_ = false;
    RobotOcctWorkspace* occtWorkspace_ = nullptr;
};

#endif // _ROBOTVIEW_OSG_SOLID_MODELING_DIALOG_H_
