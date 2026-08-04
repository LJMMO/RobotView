#include "ui/osg/RobotOsgModelEditController.h"

#include "io/RobotOcctModelImporter.h"
#include "solid/RobotOcctBoxCut.h"
#include "solid/RobotOcctCircularCut.h"
#include "solid/RobotOcctCircularFill.h"
#include "solid/RobotOcctSolidStore.h"

#include <QtConcurrent/QtConcurrentRun>
#include <QFutureWatcher>
#include <QTimer>

#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <osg/Matrix>
#include <TopoDS_Shape.hxx>

namespace
{
    constexpr int kLongPressHoldMs = 400;
    constexpr int kLongPressRepeatMs = 280;

    struct MeshTaskResult
    {
        bool success = false;
        QString modelId;
        RobotOcctMeshData mesh;
        QString errorMessage;
        TopoDS_Shape updatedShape;
        bool hasUpdatedShape = false;
    };

    bool applyEditTool(
        RobotOsgModelEditTool tool,
        TopoDS_Shape& shape,
        const gp_Pnt& center,
        const gp_Dir& axisIntoBody,
        double primarySize,
        double depth,
        std::string& errorMessage)
    {
        switch (tool)
        {
        case RobotOsgModelEditTool::CircularFill:
            return RobotOcctCircularFill::apply(shape, center, axisIntoBody, primarySize, depth, errorMessage);
        case RobotOsgModelEditTool::BoxCut:
            return RobotOcctBoxCut::apply(shape, center, axisIntoBody, primarySize, depth, errorMessage);
        case RobotOsgModelEditTool::CircularExcavation:
        default:
            return RobotOcctCircularCut::apply(shape, center, axisIntoBody, primarySize, depth, errorMessage);
        }
    }

    QString statusMessageForTool(RobotOsgModelEditTool tool, bool inProgress)
    {
        switch (tool)
        {
        case RobotOsgModelEditTool::CircularFill:
            return inProgress ? QObject::tr("正在填充…") : QObject::tr("填充完成");
        case RobotOsgModelEditTool::VisualHole:
            return inProgress ? QObject::tr("正在添加视觉挖洞…") : QObject::tr("视觉挖洞已添加");
        case RobotOsgModelEditTool::BoxCut:
            return inProgress ? QObject::tr("正在盒形切除…") : QObject::tr("盒形切除完成");
        case RobotOsgModelEditTool::CircularExcavation:
        default:
            return inProgress ? QObject::tr("正在挖槽…") : QObject::tr("挖槽完成");
        }
    }

    QString failureMessageForTool(RobotOsgModelEditTool tool)
    {
        switch (tool)
        {
        case RobotOsgModelEditTool::VisualHole:
            return QObject::tr("视觉挖洞失败");
        case RobotOsgModelEditTool::CircularFill:
            return QObject::tr("填充失败");
        case RobotOsgModelEditTool::BoxCut:
            return QObject::tr("盒形切除失败");
        case RobotOsgModelEditTool::CircularExcavation:
        default:
            return QObject::tr("挖槽失败");
        }
    }

    osg::Vec3d worldAxisForFillDirection(
        const RobotOsgModelSurfaceHit& hit,
        RobotOsgFillDirectionMode mode)
    {
        switch (mode)
        {
        case RobotOsgFillDirectionMode::AgainstSurfaceNormal:
            return -hit.worldNormal;
        case RobotOsgFillDirectionMode::WorldPositiveZ:
            return osg::Vec3d(0.0, 0.0, 1.0);
        case RobotOsgFillDirectionMode::WorldNegativeZ:
            return osg::Vec3d(0.0, 0.0, -1.0);
        case RobotOsgFillDirectionMode::WorldPositiveX:
            return osg::Vec3d(1.0, 0.0, 0.0);
        case RobotOsgFillDirectionMode::WorldNegativeX:
            return osg::Vec3d(-1.0, 0.0, 0.0);
        case RobotOsgFillDirectionMode::WorldPositiveY:
            return osg::Vec3d(0.0, 1.0, 0.0);
        case RobotOsgFillDirectionMode::WorldNegativeY:
            return osg::Vec3d(0.0, -1.0, 0.0);
        case RobotOsgFillDirectionMode::AlongSurfaceNormal:
        default:
            return hit.worldNormal;
        }
    }

    osg::Vec3d transformDirection(const osg::Matrixd& matrix, const osg::Vec3d& direction)
    {
        osg::Matrixd rotationMatrix = matrix;
        rotationMatrix.setTrans(0.0, 0.0, 0.0);
        return osg::Matrixd::transform3x3(rotationMatrix, direction);
    }

    MeshTaskResult runEditTaskImpl(
        RobotOcctSolidStore* solidStore,
        const QString& modelId,
        RobotOsgModelEditTool tool,
        const gp_Pnt& center,
        const gp_Dir& axisIntoBody,
        double primarySize,
        double depth)
    {
        MeshTaskResult result;
        result.modelId = modelId;

        RobotOcctEditableSolid* solid =
            solidStore ? solidStore->findSolid(modelId.toStdString()) : nullptr;
        if (!solid || !solid->isValid())
        {
            result.errorMessage = QStringLiteral("未找到可编辑 CAD 实体");
            return result;
        }

        TopoDS_Shape shape = solid->shape();
        std::string errorMessage;
        if (!applyEditTool(tool, shape, center, axisIntoBody, primarySize, depth, errorMessage))
        {
            result.errorMessage = QString::fromUtf8(errorMessage.c_str());
            return result;
        }

        if (!RobotOcctModelImporter::tessellateShape(shape, result.mesh, errorMessage))
        {
            result.errorMessage = QString::fromUtf8(errorMessage.c_str());
            return result;
        }

        result.updatedShape = shape;
        result.hasUpdatedShape = true;
        result.success = true;
        return result;
    }

    MeshTaskResult runTessellateTaskImpl(RobotOcctSolidStore* solidStore, const QString& modelId)
    {
        MeshTaskResult result;
        result.modelId = modelId;

        RobotOcctEditableSolid* solid =
            solidStore ? solidStore->findSolid(modelId.toStdString()) : nullptr;
        if (!solid || !solid->isValid())
        {
            result.errorMessage = QStringLiteral("未找到可编辑 CAD 实体");
            return result;
        }

        std::string errorMessage;
        if (!solid->tessellate(result.mesh, errorMessage))
        {
            result.errorMessage = QString::fromUtf8(errorMessage.c_str());
            return result;
        }

        result.success = true;
        return result;
    }

    gp_Dir resolveOperationAxis(
        RobotOsgModelEditTool toolType,
        RobotOsgFillDirectionMode fillDirectionMode,
        const RobotOsgModelSurfaceHit& hit)
    {
        if (!hit.valid)
        {
            return gp_Dir(0.0, 0.0, 1.0);
        }

        osg::Vec3d axisShape = hit.shapeNormal;
        if (toolType == RobotOsgModelEditTool::CircularFill &&
            fillDirectionMode != RobotOsgFillDirectionMode::AlongSurfaceNormal)
        {
            const osg::Vec3d axisWorld = worldAxisForFillDirection(hit, fillDirectionMode);
            const osg::Matrixd shapeFromWorld = osg::Matrixd::inverse(hit.wrapperWorldMatrix);
            axisShape = transformDirection(shapeFromWorld, axisWorld);
        }

        const double axisLength = axisShape.length();
        if (axisLength <= 1.0e-12)
        {
            return gp_Dir(hit.shapeNormal.x(), hit.shapeNormal.y(), hit.shapeNormal.z());
        }

        axisShape /= axisLength;
        return gp_Dir(axisShape.x(), axisShape.y(), axisShape.z());
    }
}

struct RobotOsgModelEditController::CutAsyncImpl
{
    QFutureWatcher<MeshTaskResult> watcher;
    bool restoreTask = false;
    RobotOsgModelEditTool tool = RobotOsgModelEditTool::CircularExcavation;
};

RobotOsgModelEditController::RobotOsgModelEditController(QObject* parent)
    : QObject(parent)
    , cutAsync_(std::make_unique<CutAsyncImpl>())
{
    longPressHoldTimer_ = new QTimer(this);
    longPressHoldTimer_->setSingleShot(true);
    connect(longPressHoldTimer_, &QTimer::timeout, this, &RobotOsgModelEditController::onLongPressHoldTimeout);

    longPressRepeatTimer_ = new QTimer(this);
    connect(longPressRepeatTimer_, &QTimer::timeout, this, &RobotOsgModelEditController::onLongPressRepeatTimeout);

    connect(&cutAsync_->watcher, &QFutureWatcher<MeshTaskResult>::finished, this, [this]() {
        if (cutAsync_->restoreTask)
        {
            onRestoreTaskFinished();
        }
        else
        {
            onCutTaskFinished();
        }
    });
}

RobotOsgModelEditController::~RobotOsgModelEditController() = default;

void RobotOsgModelEditController::setViewer(
    osgViewer::Viewer* viewer,
    osg::Group* contentRoot,
    osg::Group* previewRoot)
{
    picker_.setViewer(viewer);
    picker_.setContentRoot(contentRoot);
    preview_.attachTo(previewRoot);
}

void RobotOsgModelEditController::setActive(bool active)
{
    active_ = active;
    if (!active_)
    {
        stopLongPressSession();
        clearPreview();
    }
}

void RobotOsgModelEditController::setTargetModelId(const QString& modelId)
{
    targetModelId_ = modelId;
    clearPreview();
}

void RobotOsgModelEditController::setToolParameters(double primarySize, double depth)
{
    primarySize_ = primarySize;
    depth_ = depth;
}

void RobotOsgModelEditController::setToolType(RobotOsgModelEditTool tool)
{
    toolType_ = tool;
    clearPreview();
}

void RobotOsgModelEditController::setFillDirectionMode(RobotOsgFillDirectionMode mode)
{
    fillDirectionMode_ = mode;
    clearPreview();
}

void RobotOsgModelEditController::setInteractionMode(RobotOsgCutInteractionMode mode)
{
    interactionMode_ = mode;
    stopLongPressSession();
}

void RobotOsgModelEditController::setCutCompleteHandler(
    std::function<void(const QString& modelId, const RobotOcctMeshData& mesh)> handler)
{
    cutCompleteHandler_ = std::move(handler);
}

void RobotOsgModelEditController::setVisualHoleHandler(
    std::function<bool(const QString&, const RobotOsgModelSurfaceHit&, double, double)> handler)
{
    visualHoleHandler_ = std::move(handler);
}

void RobotOsgModelEditController::clearPreview()
{
    preview_.clear();
}

void RobotOsgModelEditController::setBusy(bool busy)
{
    if (cutBusy_ == busy)
    {
        return;
    }

    cutBusy_ = busy;
    Q_EMIT cutBusyChanged(busy);
}

void RobotOsgModelEditController::updateHover(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    lastPointerX_ = x;
    lastPointerY_ = y;
    lastWidgetWidth_ = widgetWidth;
    lastWidgetHeight_ = widgetHeight;

    if (!active_ || targetModelId_.isEmpty())
    {
        clearPreview();
        return;
    }

    const RobotOsgModelSurfaceHit hit = picker_.pickModelSurface(targetModelId_, x, y, widgetHeight);
    if (!hit.valid)
    {
        clearPreview();
        return;
    }

    preview_.updateToolPreview(toolType_, hit.worldPoint, hit.worldNormal, primarySize_);
    if (toolType_ == RobotOsgModelEditTool::CircularFill &&
        fillDirectionMode_ != RobotOsgFillDirectionMode::AlongSurfaceNormal)
    {
        osg::Vec3d previewAxis = worldAxisForFillDirection(hit, fillDirectionMode_);
        const double previewLength = previewAxis.length();
        if (previewLength > 1.0e-12)
        {
            previewAxis /= previewLength;
            preview_.updateToolPreview(toolType_, hit.worldPoint, previewAxis, primarySize_);
        }
    }
}

void RobotOsgModelEditController::tryEditAt(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight,
    bool quietOnMiss)
{
    if (!active_ || targetModelId_.isEmpty())
    {
        return;
    }

    if (cutBusy_)
    {
        if (interactionMode_ == RobotOsgCutInteractionMode::LongPress && longPressEngaged_)
        {
            pendingCutAfterBusy_ = true;
            pendingCutX_ = x;
            pendingCutY_ = y;
        }
        return;
    }

    const RobotOsgModelSurfaceHit hit = picker_.pickModelSurface(targetModelId_, x, y, widgetHeight);
    if (!hit.valid)
    {
        if (!quietOnMiss)
        {
            Q_EMIT statusMessage(tr("未命中可操作模型表面"));
        }
        return;
    }

    if (toolType_ == RobotOsgModelEditTool::VisualHole)
    {
        applyVisualHoleAt(hit);
        return;
    }

    startEditAsync(hit);
}

void RobotOsgModelEditController::applyVisualHoleAt(const RobotOsgModelSurfaceHit& hit)
{
    if (!visualHoleHandler_)
    {
        Q_EMIT statusMessage(tr("视觉挖洞处理器未就绪"));
        Q_EMIT cutCompleted(false);
        return;
    }

    const bool success = visualHoleHandler_(targetModelId_, hit, primarySize_, depth_);
    if (success)
    {
        Q_EMIT statusMessage(statusMessageForTool(RobotOsgModelEditTool::VisualHole, false));
        Q_EMIT cutCompleted(true);
    }
    else
    {
        Q_EMIT statusMessage(tr("视觉挖洞失败"));
        Q_EMIT cutCompleted(false);
    }
}

void RobotOsgModelEditController::handleOperationPress(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    lastPointerX_ = x;
    lastPointerY_ = y;
    lastWidgetWidth_ = widgetWidth;
    lastWidgetHeight_ = widgetHeight;
    updateHover(x, y, widgetWidth, widgetHeight);

    if (interactionMode_ == RobotOsgCutInteractionMode::Click)
    {
        tryEditAt(x, y, widgetWidth, widgetHeight, false);
        return;
    }

    stopLongPressSession();
    longPressHoldTimer_->start(kLongPressHoldMs);
}

void RobotOsgModelEditController::handleOperationMove(
    int x,
    int y,
    int widgetWidth,
    int widgetHeight)
{
    lastPointerX_ = x;
    lastPointerY_ = y;
    lastWidgetWidth_ = widgetWidth;
    lastWidgetHeight_ = widgetHeight;
    updateHover(x, y, widgetWidth, widgetHeight);

    if (interactionMode_ == RobotOsgCutInteractionMode::LongPress && longPressEngaged_)
    {
        tryEditAt(x, y, widgetWidth, widgetHeight, true);
    }
}

void RobotOsgModelEditController::handleOperationRelease()
{
    stopLongPressSession();
}

void RobotOsgModelEditController::stopLongPressSession()
{
    longPressHoldTimer_->stop();
    longPressRepeatTimer_->stop();
    longPressEngaged_ = false;
    pendingCutAfterBusy_ = false;
}

void RobotOsgModelEditController::onLongPressHoldTimeout()
{
    if (!active_ || interactionMode_ != RobotOsgCutInteractionMode::LongPress)
    {
        return;
    }

    longPressEngaged_ = true;
    tryEditAt(lastPointerX_, lastPointerY_, lastWidgetWidth_, lastWidgetHeight_, true);
    longPressRepeatTimer_->start(kLongPressRepeatMs);
}

void RobotOsgModelEditController::onLongPressRepeatTimeout()
{
    if (!active_ || !longPressEngaged_)
    {
        return;
    }

    tryEditAt(lastPointerX_, lastPointerY_, lastWidgetWidth_, lastWidgetHeight_, true);
}

void RobotOsgModelEditController::startEditAsync(const RobotOsgModelSurfaceHit& hit)
{
    const gp_Pnt center(hit.shapePoint.x(), hit.shapePoint.y(), hit.shapePoint.z());
    const gp_Dir axisIntoBody = resolveOperationAxis(toolType_, fillDirectionMode_, hit);

    setBusy(true);
    cutAsync_->tool = toolType_;
    Q_EMIT statusMessage(statusMessageForTool(toolType_, true));

    const QString modelId = targetModelId_;
    const RobotOsgModelEditTool tool = toolType_;
    const double primarySize = primarySize_;
    const double depth = depth_;

    cutAsync_->restoreTask = false;
    RobotOcctSolidStore* solidStore = solidStore_;
    QFuture<MeshTaskResult> future = QtConcurrent::run(
        [solidStore, modelId, tool, center, axisIntoBody, primarySize, depth]() {
            return runEditTaskImpl(solidStore, modelId, tool, center, axisIntoBody, primarySize, depth);
        });
    cutAsync_->watcher.setFuture(future);
}

void RobotOsgModelEditController::restoreImportStateAsync(const QString& modelId)
{
    if (cutBusy_ || modelId.isEmpty())
    {
        return;
    }

    if (!solidStore_ || !solidStore_->restoreImportShape(modelId.toStdString()))
    {
        Q_EMIT statusMessage(tr("无法恢复导入状态（无快照）"));
        Q_EMIT restoreCompleted(false);
        return;
    }

    setBusy(true);
    Q_EMIT statusMessage(tr("正在恢复导入状态…"));

    cutAsync_->restoreTask = true;
    RobotOcctSolidStore* solidStore = solidStore_;
    QFuture<MeshTaskResult> future = QtConcurrent::run([solidStore, modelId]() {
        return runTessellateTaskImpl(solidStore, modelId);
    });
    cutAsync_->watcher.setFuture(future);
}

void RobotOsgModelEditController::onCutTaskFinished()
{
    const MeshTaskResult result = cutAsync_->watcher.result();
    const RobotOsgModelEditTool tool = cutAsync_->tool;
    setBusy(false);

    if (result.success)
    {
        if (result.hasUpdatedShape &&
            (!solidStore_ ||
             !solidStore_->updateShape(result.modelId.toStdString(), result.updatedShape)))
        {
            Q_EMIT statusMessage(tr("更新 CAD 实体失败"));
            Q_EMIT cutCompleted(false);
            return;
        }

        if (cutCompleteHandler_)
        {
            cutCompleteHandler_(result.modelId, result.mesh);
        }
        Q_EMIT statusMessage(statusMessageForTool(tool, false));
        Q_EMIT cutCompleted(true);
    }
    else
    {
        Q_EMIT statusMessage(result.errorMessage.isEmpty()
            ? failureMessageForTool(tool)
            : result.errorMessage);
        Q_EMIT cutCompleted(false);
    }

    if (pendingCutAfterBusy_ && longPressEngaged_)
    {
        pendingCutAfterBusy_ = false;
        tryEditAt(pendingCutX_, pendingCutY_, lastWidgetWidth_, lastWidgetHeight_, true);
    }
}

void RobotOsgModelEditController::onRestoreTaskFinished()
{
    const MeshTaskResult result = cutAsync_->watcher.result();
    setBusy(false);

    if (result.success)
    {
        if (cutCompleteHandler_)
        {
            cutCompleteHandler_(result.modelId, result.mesh);
        }
        Q_EMIT statusMessage(tr("已恢复导入状态"));
        Q_EMIT restoreCompleted(true);
        return;
    }

    Q_EMIT statusMessage(result.errorMessage.isEmpty()
        ? tr("恢复导入状态失败")
        : result.errorMessage);
    Q_EMIT restoreCompleted(false);
}
