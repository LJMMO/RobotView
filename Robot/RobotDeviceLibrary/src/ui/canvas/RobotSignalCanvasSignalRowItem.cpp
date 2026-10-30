#include "ui/canvas/RobotSignalCanvasSignalRowItem.h"

#include "ui/canvas/RobotSignalCanvasMetrics.h"

#include <QGraphicsSceneMouseEvent>
#include <QGraphicsSimpleTextItem>
#include <QPainter>

RobotSignalCanvasSignalRowItem::RobotSignalCanvasSignalRowItem(
    const QString& label,
    RobotSignalCanvasSignalKind kind,
    const QString& objectId,
    QGraphicsItem* parent)
    : QGraphicsObject(parent)
    , objectId_(objectId)
    , signalKind_(kind)
{
    labelItem_ = new QGraphicsSimpleTextItem(label, this);
    labelItem_->setPos(RobotSignalCanvasMetrics::kGroupPadding + RobotSignalCanvasMetrics::kPortRadius * 2.0 + 4.0, 8.0);

    inputPort_ = new RobotSignalCanvasPortItem(
        RobotSignalCanvasPortSide::Input,
        kind,
        objectId,
        this);
    inputPort_->setPos(0.0, RobotSignalCanvasMetrics::kRowHeight * 0.5);

    outputPort_ = new RobotSignalCanvasPortItem(
        RobotSignalCanvasPortSide::Output,
        kind,
        objectId,
        this);
    outputPort_->setPos(
        RobotSignalCanvasMetrics::kGroupWidth - RobotSignalCanvasMetrics::kGroupPadding * 2.0,
        RobotSignalCanvasMetrics::kRowHeight * 0.5);
}

QRectF RobotSignalCanvasSignalRowItem::boundingRect() const
{
    return QRectF(
        0.0,
        0.0,
        RobotSignalCanvasMetrics::kGroupWidth - RobotSignalCanvasMetrics::kGroupPadding * 2.0,
        RobotSignalCanvasMetrics::kRowHeight);
}

void RobotSignalCanvasSignalRowItem::paint(
    QPainter* painter,
    const QStyleOptionGraphicsItem* option,
    QWidget* widget)
{
    Q_UNUSED(option)
    Q_UNUSED(widget)
    painter->setPen(Qt::NoPen);
    painter->setBrush(QColor(250, 250, 250, 40));
    painter->drawRect(boundingRect());
}

void RobotSignalCanvasSignalRowItem::mouseDoubleClickEvent(QGraphicsSceneMouseEvent* event)
{
    if (event->button() == Qt::LeftButton)
    {
        emit rowEditRequested(signalKind_, objectId_);
        event->accept();
        return;
    }
    QGraphicsObject::mouseDoubleClickEvent(event);
}
