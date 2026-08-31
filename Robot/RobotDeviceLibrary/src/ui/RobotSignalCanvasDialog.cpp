#include "ui/RobotSignalCanvasDialog.h"

#include "ui/RobotSignalEditDialogs.h"
#include "ui/canvas/RobotSignalCanvasGroupBoxItem.h"
#include "ui/canvas/RobotSignalCanvasMetrics.h"
#include "ui/canvas/RobotSignalCanvasPortItem.h"
#include "ui/canvas/RobotSignalCanvasSignalRowItem.h"
#include "ui/canvas/RobotSignalCanvasWireItem.h"

#include <QCloseEvent>
#include <QGraphicsLineItem>
#include <QGraphicsScene>
#include <QGraphicsSimpleTextItem>
#include <QGraphicsView>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPen>
#include <QVBoxLayout>
#include <QUuid>
#include <algorithm>

namespace
{
QString newId()
{
    return QUuid::createUuid().toString(QUuid::WithoutBraces);
}
} // namespace

RobotSignalCanvasDialog::RobotSignalCanvasDialog(RobotSignalBindingEngine* engine, QWidget* parent)
    : QDialog(parent)
    , engine_(engine)
{
    setWindowTitle(tr("信号画板"));
    resize(1100, 720);
    setModal(false);

    scene_ = new QGraphicsScene(this);
    view_ = new QGraphicsView(scene_, this);
    view_->setRenderHint(QPainter::Antialiasing, true);
    view_->setDragMode(QGraphicsView::ScrollHandDrag);
    view_->setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    view_->viewport()->installEventFilter(this);

    auto* root = new QVBoxLayout(this);
    root->addWidget(view_);

    layoutSaveTimer_.setSingleShot(true);
    layoutSaveTimer_.setInterval(500);
    connect(&layoutSaveTimer_, &QTimer::timeout, this, &RobotSignalCanvasDialog::saveLayout);

    if (engine_)
    {
        connect(engine_, &RobotSignalBindingEngine::graphChanged, this, &RobotSignalCanvasDialog::onGraphChanged);
    }

    rebuildScene();
}

void RobotSignalCanvasDialog::setArmCatalogProvider(std::function<QVector<ArmCatalogEntry>()> provider)
{
    armCatalogProvider_ = std::move(provider);
}

void RobotSignalCanvasDialog::highlightBinding(const QString& bindingId)
{
    highlightedBindingId_ = bindingId;
    rebuildScene();
}

void RobotSignalCanvasDialog::refreshFromGraph()
{
    rebuildScene();
}

void RobotSignalCanvasDialog::closeEvent(QCloseEvent* event)
{
    saveLayout();
    QDialog::closeEvent(event);
}

void RobotSignalCanvasDialog::keyPressEvent(QKeyEvent* event)
{
    if (event->key() == Qt::Key_Delete)
    {
        removeSelectedBinding();
        event->accept();
        return;
    }
    QDialog::keyPressEvent(event);
}

bool RobotSignalCanvasDialog::eventFilter(QObject* watched, QEvent* event)
{
    if (watched == view_->viewport() && wireDragFromPort_)
    {
        if (event->type() == QEvent::MouseMove)
        {
            auto* mouseEvent = static_cast<QMouseEvent*>(event);
            onWireDragMoved(view_->mapToScene(mouseEvent->pos()));
            return true;
        }
        if (event->type() == QEvent::MouseButtonRelease && static_cast<QMouseEvent*>(event)->button() == Qt::LeftButton)
        {
            auto* mouseEvent = static_cast<QMouseEvent*>(event);
            RobotSignalCanvasPortItem* targetPort = nullptr;
            const QList<QGraphicsItem*> hits = scene_->items(view_->mapToScene(mouseEvent->pos()));
            for (QGraphicsItem* hit : hits)
            {
                if (auto* port = dynamic_cast<RobotSignalCanvasPortItem*>(hit))
                {
                    targetPort = port;
                    break;
                }
            }
            onWireDragFinished(targetPort);
            return true;
        }
    }
    return QDialog::eventFilter(watched, event);
}

void RobotSignalCanvasDialog::onGraphChanged()
{
    rebuildScene();
}

void RobotSignalCanvasDialog::onGroupMoved()
{
    updateAllWires();
    scheduleLayoutSave();
}

void RobotSignalCanvasDialog::onWireDragStarted(RobotSignalCanvasPortItem* port)
{
    if (!port || port->side() != RobotSignalCanvasPortSide::Output)
    {
        return;
    }
    wireDragFromPort_ = port;
    if (!rubberBandLine_)
    {
        rubberBandLine_ = scene_->addLine(QLineF(), QPen(Qt::darkMagenta, 2, Qt::DashLine));
        rubberBandLine_->setZValue(20.0);
    }
    rubberBandLine_->setLine(QLineF(port->anchorScenePos(), port->anchorScenePos()));
}

void RobotSignalCanvasDialog::onWireDragMoved(const QPointF& scenePos)
{
    if (!wireDragFromPort_ || !rubberBandLine_)
    {
        return;
    }
    rubberBandLine_->setLine(QLineF(wireDragFromPort_->anchorScenePos(), scenePos));
}

void RobotSignalCanvasDialog::onWireDragFinished(RobotSignalCanvasPortItem* port)
{
    if (wireDragFromPort_ && port && port->acceptsWireFrom(wireDragFromPort_.data()))
    {
        createBindingBetweenPorts(wireDragFromPort_.data(), port);
    }
    wireDragFromPort_.clear();
    if (rubberBandLine_)
    {
        scene_->removeItem(rubberBandLine_);
        delete rubberBandLine_;
        rubberBandLine_ = nullptr;
    }
}

void RobotSignalCanvasDialog::scheduleLayoutSave()
{
    layoutSaveTimer_.start();
}

QString RobotSignalCanvasDialog::armTitleForId(const QString& armId) const
{
    if (armId == QString::fromLatin1(RobotSignalCanvasMetrics::kUnassignedArmGroupId))
    {
        return tr("未分配");
    }
    if (armCatalogProvider_)
    {
        for (const ArmCatalogEntry& entry : armCatalogProvider_())
        {
            if (entry.id == armId)
            {
                return entry.name;
            }
        }
    }
    return armId;
}

void RobotSignalCanvasDialog::registerPort(RobotSignalCanvasPortItem* port)
{
    if (!port)
    {
        return;
    }
    connect(port, &RobotSignalCanvasPortItem::wireDragStarted, this, &RobotSignalCanvasDialog::onWireDragStarted);
    if (port->signalKind() == RobotSignalCanvasSignalKind::Virtual)
    {
        if (port->side() == RobotSignalCanvasPortSide::Output)
        {
            virtualOutputPorts_.insert(port->objectId(), port);
        }
        else
        {
            virtualInputPorts_.insert(port->objectId(), port);
        }
    }
    else if (port->side() == RobotSignalCanvasPortSide::Input)
    {
        physicalInputPorts_.insert(port->objectId(), port);
    }
    else
    {
        physicalOutputPorts_.insert(port->objectId(), port);
    }
}

RobotSignalCanvasPortItem* RobotSignalCanvasDialog::virtualOutputPort(const QString& virtualId) const
{
    return virtualOutputPorts_.value(virtualId, nullptr);
}

RobotSignalCanvasPortItem* RobotSignalCanvasDialog::virtualInputPort(const QString& virtualId) const
{
    return virtualInputPorts_.value(virtualId, nullptr);
}

RobotSignalCanvasPortItem* RobotSignalCanvasDialog::physicalInputPort(const QString& endpointId) const
{
    return physicalInputPorts_.value(endpointId, nullptr);
}

RobotSignalCanvasPortItem* RobotSignalCanvasDialog::physicalOutputPort(const QString& endpointId) const
{
    return physicalOutputPorts_.value(endpointId, nullptr);
}

QPointF RobotSignalCanvasDialog::layoutPosition(
    const QString& objectId,
    const QString& kind,
    const QPointF& fallback) const
{
    if (!engine_)
    {
        return fallback;
    }
    for (const RobotSignalCanvasNodeLayout& layout : engine_->graph().canvasLayout)
    {
        if (layout.objectId == objectId && layout.kind == kind)
        {
            return layout.position;
        }
    }
    return fallback;
}

void RobotSignalCanvasDialog::saveLayout()
{
    if (!engine_)
    {
        return;
    }

    RobotSignalGraph graph = engine_->graph();
    graph.canvasLayout.erase(
        std::remove_if(
            graph.canvasLayout.begin(),
            graph.canvasLayout.end(),
            [](const RobotSignalCanvasNodeLayout& layout) {
                return layout.kind == QStringLiteral("armGroup") || layout.kind == QStringLiteral("sessionGroup");
            }),
        graph.canvasLayout.end());

    for (RobotSignalCanvasGroupBoxItem* group : groupBoxes_)
    {
        if (!group)
        {
            continue;
        }
        RobotSignalCanvasNodeLayout layout;
        layout.objectId = group->groupId();
        layout.kind = group->groupKind();
        layout.position = group->pos();
        graph.canvasLayout.push_back(layout);
    }
    engine_->setGraph(graph);
}

void RobotSignalCanvasDialog::createBindingBetweenPorts(
    RobotSignalCanvasPortItem* fromPort,
    RobotSignalCanvasPortItem* toPort)
{
    if (!engine_ || !fromPort || !toPort)
    {
        return;
    }
    if (!toPort->acceptsWireFrom(fromPort))
    {
        return;
    }

    RobotSignalGraph graph = engine_->graph();
    for (int index = graph.bindings.size() - 1; index >= 0; --index)
    {
        const RobotSignalBinding& existing = graph.bindings.at(index);
        if (existing.targetId == toPort->objectId() ||
            (existing.sourceId == fromPort->objectId() && existing.targetId == toPort->objectId()))
        {
            graph.bindings.removeAt(index);
        }
    }

    RobotSignalBinding binding;
    binding.id = newId();
    binding.sourceId = fromPort->objectId();
    binding.targetId = toPort->objectId();
    graph.bindings.push_back(binding);
    engine_->setGraph(graph);
    engine_->syncBinding(binding, false, nullptr);

    RobotSignalBinding edited = binding;
    if (RobotSignalEditDialogs::editSignalBinding(&edited, engine_->graph(), this))
    {
        RobotSignalGraph updatedGraph = engine_->graph();
        for (RobotSignalBinding& existing : updatedGraph.bindings)
        {
            if (existing.id == edited.id)
            {
                existing = edited;
                break;
            }
        }
        engine_->setGraph(updatedGraph);
        engine_->syncBinding(edited, false, nullptr);
        emit bindingEdited(edited);
    }
}

void RobotSignalCanvasDialog::onRowEditRequested(
    RobotSignalCanvasSignalKind kind,
    const QString& objectId)
{
    if (!engine_)
    {
        return;
    }

    const RobotSignalGraph& graph = engine_->graph();
    if (kind == RobotSignalCanvasSignalKind::Virtual)
    {
        const RobotVirtualSignal* signal = graph.findVirtualSignal(objectId);
        if (!signal)
        {
            return;
        }

        QStringList armIds;
        QStringList armNames;
        if (armCatalogProvider_)
        {
            for (const ArmCatalogEntry& entry : armCatalogProvider_())
            {
                armIds.append(entry.id);
                armNames.append(entry.name);
            }
        }

        RobotSignalEditDialogs::VirtualSignalEditResult result;
        if (!RobotSignalEditDialogs::editVirtualSignal(
                &result,
                *signal,
                engine_->cachedObjectValue(signal->id),
                armIds,
                armNames,
                graph,
                engine_,
                this))
        {
            return;
        }
        emit virtualSignalEdited(result.signal, result.value, result.valueChanged);
        return;
    }

    const RobotPhysicalEndpoint* endpoint = graph.findEndpoint(objectId);
    if (!endpoint)
    {
        return;
    }

    QStringList sessionNames;
    QStringList sessionIds;
    for (const RobotCommSession& session : graph.sessions)
    {
        sessionNames.append(session.name);
        sessionIds.append(session.id);
    }

    RobotPhysicalEndpoint edited = *endpoint;
    if (!RobotSignalEditDialogs::editPhysicalEndpoint(&edited, sessionNames, sessionIds, engine_, this))
    {
        return;
    }
    emit endpointEdited(edited);
}

void RobotSignalCanvasDialog::removeSelectedBinding()
{
    if (!engine_ || !scene_)
    {
        return;
    }

    const QList<QGraphicsItem*> selected = scene_->selectedItems();
    if (selected.isEmpty())
    {
        return;
    }

    const QString kind = selected.first()->data(0).toString();
    const QString bindingId = selected.first()->data(1).toString();
    if (kind != QStringLiteral("binding"))
    {
        return;
    }

    RobotSignalGraph graph = engine_->graph();
    graph.bindings.erase(
        std::remove_if(
            graph.bindings.begin(),
            graph.bindings.end(),
            [&](const RobotSignalBinding& binding) { return binding.id == bindingId; }),
        graph.bindings.end());
    engine_->setGraph(graph);
}

void RobotSignalCanvasDialog::updateAllWires()
{
    for (RobotSignalCanvasWireItem* wire : wireItems_)
    {
        if (wire)
        {
            wire->updatePath();
        }
    }
}

void RobotSignalCanvasDialog::rebuildScene()
{
    if (!engine_ || !scene_)
    {
        return;
    }

    scene_->clear();
    groupBoxes_.clear();
    wireItems_.clear();
    virtualOutputPorts_.clear();
    virtualInputPorts_.clear();
    physicalInputPorts_.clear();
    physicalOutputPorts_.clear();
    wireDragFromPort_.clear();
    rubberBandLine_ = nullptr;

    const RobotSignalGraph& graph = engine_->graph();

    QHash<QString, QVector<const RobotVirtualSignal*>> virtualByArm;
    for (const RobotVirtualSignal& signal : graph.virtualSignals)
    {
        const QString armKey = signal.armId.isEmpty()
            ? QString::fromLatin1(RobotSignalCanvasMetrics::kUnassignedArmGroupId)
            : signal.armId;
        virtualByArm[armKey].push_back(&signal);
    }

    double armY = 40.0;
    for (auto it = virtualByArm.constBegin(); it != virtualByArm.constEnd(); ++it)
    {
        if (it.value().isEmpty())
        {
            continue;
        }

        const QString armId = it.key();
        const QPointF pos = layoutPosition(
            armId,
            QStringLiteral("armGroup"),
            QPointF(RobotSignalCanvasMetrics::kDefaultArmColumnX, armY));

        auto* group = new RobotSignalCanvasGroupBoxItem(
            QStringLiteral("armGroup"),
            armId,
            armTitleForId(armId));
        scene_->addItem(group);
        group->setPos(pos);
        connect(group, &RobotSignalCanvasGroupBoxItem::groupMoved, this, &RobotSignalCanvasDialog::onGroupMoved);

        for (const RobotVirtualSignal* signal : it.value())
        {
            group->addVirtualSignalRow(signal->id, signal->name);
        }
        group->finalizeLayout();
        groupBoxes_.push_back(group);

        for (RobotSignalCanvasSignalRowItem* row : group->rows())
        {
            if (!row)
            {
                continue;
            }
            registerPort(row->inputPort());
            registerPort(row->outputPort());
            connect(
                row,
                &RobotSignalCanvasSignalRowItem::rowEditRequested,
                this,
                &RobotSignalCanvasDialog::onRowEditRequested);
        }

        armY += group->boundingRect().height() + RobotSignalCanvasMetrics::kGroupVerticalGap;
    }

    double sessionY = 40.0;
    for (const RobotCommSession& session : graph.sessions)
    {
        const QPointF pos = layoutPosition(
            session.id,
            QStringLiteral("sessionGroup"),
            QPointF(RobotSignalCanvasMetrics::kDefaultSessionColumnX, sessionY));

        auto* group = new RobotSignalCanvasGroupBoxItem(
            QStringLiteral("sessionGroup"),
            session.id,
            session.name);
        scene_->addItem(group);
        group->setPos(pos);
        connect(group, &RobotSignalCanvasGroupBoxItem::groupMoved, this, &RobotSignalCanvasDialog::onGroupMoved);

        for (const RobotPhysicalEndpoint& endpoint : graph.endpoints)
        {
            if (endpoint.sessionId != session.id)
            {
                continue;
            }
            group->addPhysicalEndpointRow(endpoint.id, endpoint.name);
        }
        group->finalizeLayout();
        groupBoxes_.push_back(group);

        for (RobotSignalCanvasSignalRowItem* row : group->rows())
        {
            if (!row)
            {
                continue;
            }
            registerPort(row->inputPort());
            registerPort(row->outputPort());
            connect(
                row,
                &RobotSignalCanvasSignalRowItem::rowEditRequested,
                this,
                &RobotSignalCanvasDialog::onRowEditRequested);
        }

        sessionY += qMax(group->boundingRect().height(), RobotSignalCanvasMetrics::kTitleHeight) +
            RobotSignalCanvasMetrics::kGroupVerticalGap;
    }

    for (const RobotSignalBinding& binding : graph.bindings)
    {
        RobotSignalCanvasPortItem* fromPort = virtualOutputPort(binding.sourceId);
        if (!fromPort)
        {
            fromPort = physicalOutputPort(binding.sourceId);
        }
        RobotSignalCanvasPortItem* toPort = virtualInputPort(binding.targetId);
        if (!toPort)
        {
            toPort = physicalInputPort(binding.targetId);
        }
        if (!fromPort || !toPort)
        {
            continue;
        }

        auto* wire = new RobotSignalCanvasWireItem(binding.id, fromPort, toPort);
        scene_->addItem(wire);
        wireItems_.push_back(wire);
        if (binding.id == highlightedBindingId_)
        {
            wire->setPen(QPen(Qt::red, 3.0));
            wire->setSelected(true);
        }
    }

    auto* hint = scene_->addSimpleText(tr("从输出端口拖到输入端口建立绑定；Delete 删除选中连线；方框可拖动"));
    hint->setPos(40, 8);
}
