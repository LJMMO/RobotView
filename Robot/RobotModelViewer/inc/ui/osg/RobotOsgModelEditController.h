#ifndef _ROBOTVIEW_OSG_MODEL_EDIT_CONTROLLER_H_
#define _ROBOTVIEW_OSG_MODEL_EDIT_CONTROLLER_H_
#include "RobotExport.h"

#include "mesh/RobotOcctMeshData.h"
#include "ui/osg/RobotOsgFillDirectionMode.h"
#include "ui/osg/RobotOsgModelEditTool.h"
#include "ui/osg/RobotOsgExcavationPreview.h"
#include "ui/osg/RobotOsgModelSurfacePicker.h"

#include <QObject>
#include <QString>

#include <functional>
#include <memory>

namespace osg
{
class Group;
}

namespace osgViewer
{
class Viewer;
}

class RobotOcctSolidStore;

enum class RobotOsgCutInteractionMode
{
    Click = 0,
    LongPress
};

class ROBOTMODELVIEWER_API RobotOsgModelEditController : public QObject
{
    Q_OBJECT

public:
    explicit RobotOsgModelEditController(QObject* parent = nullptr);
    ~RobotOsgModelEditController() override;

    void setViewer(osgViewer::Viewer* viewer, osg::Group* contentRoot, osg::Group* previewRoot);
    // 本文档的 CAD 实体库，由所属 canvas 注入。
    void setSolidStore(RobotOcctSolidStore* store) { solidStore_ = store; }
    void setActive(bool active);
    void setTargetModelId(const QString& modelId);
    void setToolParameters(double primarySize, double depth);
    void setToolType(RobotOsgModelEditTool tool);
    void setFillDirectionMode(RobotOsgFillDirectionMode mode);
    void setInteractionMode(RobotOsgCutInteractionMode mode);

    bool isBusy() const { return cutBusy_; }

    void updateHover(int x, int y, int widgetWidth, int widgetHeight);
    void handleOperationPress(int x, int y, int widgetWidth, int widgetHeight);
    void handleOperationMove(int x, int y, int widgetWidth, int widgetHeight);
    void handleOperationRelease();
    void restoreImportStateAsync(const QString& modelId);

    void setCutCompleteHandler(
        std::function<void(const QString& modelId, const RobotOcctMeshData& mesh)> handler);
    void setVisualHoleHandler(
        std::function<bool(const QString& modelId, const RobotOsgModelSurfaceHit& hit, double radius, double depth)> handler);

signals:
    void statusMessage(const QString& message);
    void cutBusyChanged(bool busy);
    void cutCompleted(bool success);
    void restoreCompleted(bool success);

private:
    struct CutAsyncImpl;

    void clearPreview();
    void setBusy(bool busy);
    void tryEditAt(int x, int y, int widgetWidth, int widgetHeight, bool quietOnMiss);
    void startEditAsync(const RobotOsgModelSurfaceHit& hit);
    void applyVisualHoleAt(const RobotOsgModelSurfaceHit& hit);
    void startRestoreAsync(const QString& modelId);
    void onCutTaskFinished();
    void onRestoreTaskFinished();
    void onLongPressHoldTimeout();
    void onLongPressRepeatTimeout();
    void stopLongPressSession();

    RobotOsgModelSurfacePicker picker_;
    RobotOsgExcavationPreview preview_;
    RobotOcctSolidStore* solidStore_ = nullptr;
    QString targetModelId_;
    double primarySize_ = 1.0;
    double depth_ = 1.0;
    RobotOsgModelEditTool toolType_ = RobotOsgModelEditTool::CircularExcavation;
    RobotOsgFillDirectionMode fillDirectionMode_ = RobotOsgFillDirectionMode::AlongSurfaceNormal;
    RobotOsgCutInteractionMode interactionMode_ = RobotOsgCutInteractionMode::Click;
    bool active_ = false;
    bool cutBusy_ = false;
    bool longPressEngaged_ = false;
    bool pendingCutAfterBusy_ = false;
    int pendingCutX_ = 0;
    int pendingCutY_ = 0;
    int lastPointerX_ = 0;
    int lastPointerY_ = 0;
    int lastWidgetWidth_ = 1;
    int lastWidgetHeight_ = 1;
    std::unique_ptr<CutAsyncImpl> cutAsync_;
    class QTimer* longPressHoldTimer_ = nullptr;
    class QTimer* longPressRepeatTimer_ = nullptr;
    std::function<void(const QString&, const RobotOcctMeshData&)> cutCompleteHandler_;
    std::function<bool(const QString&, const RobotOsgModelSurfaceHit&, double, double)> visualHoleHandler_;
};

#endif // _ROBOTVIEW_OSG_MODEL_EDIT_CONTROLLER_H_
