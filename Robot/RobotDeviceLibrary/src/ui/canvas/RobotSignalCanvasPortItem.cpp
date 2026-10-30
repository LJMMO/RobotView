#include "ui/canvas/RobotSignalCanvasPortItem.h"

#include "ui/canvas/RobotSignalCanvasMetrics.h"

#include <QGraphicsSceneMouseEvent>
#include <QPainter>

RobotSignalCanvasPortItem::RobotSignalCanvasPortItem(
    RobotSignalCanvasPortSide side,
    RobotSignalCanvasSignalKind kind,
    const QString& objectId,
    QGraphicsItem* parent)
    : QGraphicsObject(parent)
    , side_(side)
    , signalKind_(kind)
    , objectId_(objectId)
{
    setAcceptHoverEvents(true);
    setZValue(10.0);
}

QPointF RobotSignalCanvasPortItem::anchorScenePos() const
{
    return mapToScene(boundingRect().center());
}

bool RobotSignalCanvasPortItem::acceptsWireFrom(const RobotSignalCanvasPortItem* other) const
{
    if (!other || other == this)
    {
        return false;
    }
    if (side_ != RobotSignalCanvasPortSide::Input || other->side_ != RobotSignalCanvasPortSide::Output)
    {
        return false;
    }
    if (objectId_ == other->objectId())
    {
        return false;
    }
    return true;
}

QRectF RobotSignalCanvasPortItem::boundingRect() const
{
    const double diameter = RobotSignalCanvasMetrics::kPortRadius * 2.0;
    return QRectF(-RobotSignalCanvasMetrics::kPortRadius, -RobotSignalCanvasMetrics::kPortRadius, diameter, diameter);
}

void RobotSignalCanvasPortItem::paint(
    QPainter* painter,
    const QStyleOptionGraphicsItem* option,
    QWidget* widget)
{
    Q_UNUSED(option)
    Q_UNUSED(widget)

    painter->setPen(QPen(Qt::black, 1.0));
    const QColor fillColor = side_ == RobotSignalCanvasPortSide::Input ? QColor(255, 255, 255) : QColor(255, 230, 180);
    painter->setBrush(fillColor);
    painter->drawEllipse(boundingRect());
}

void RobotSignalCanvasPortItem::mousePressEvent(QGraphicsSceneMouseEvent* event)
{
    if (event->button() == Qt::LeftButton && side_ == RobotSignalCanvasPortSide::Output)
    {
        event->accept();
        emit wireDragStarted(this);
        return;
    }
    QGraphicsObject::mousePressEvent(event);
}
