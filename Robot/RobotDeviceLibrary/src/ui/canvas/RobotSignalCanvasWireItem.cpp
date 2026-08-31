#include "ui/canvas/RobotSignalCanvasWireItem.h"

#include "ui/canvas/RobotSignalCanvasPortItem.h"

#include <QPainterPath>
#include <QPen>

RobotSignalCanvasWireItem::RobotSignalCanvasWireItem(
    const QString& bindingId,
    RobotSignalCanvasPortItem* fromPort,
    RobotSignalCanvasPortItem* toPort,
    QGraphicsItem* parent)
    : QGraphicsPathItem(parent)
    , bindingId_(bindingId)
    , fromPort_(fromPort)
    , toPort_(toPort)
{
    setPen(QPen(QColor(180, 40, 140), 2.0));
    setFlag(QGraphicsItem::ItemIsSelectable, true);
    setData(0, QStringLiteral("binding"));
    setData(1, bindingId);
    setZValue(-1.0);
    updatePath();
}

void RobotSignalCanvasWireItem::updatePath()
{
    if (!fromPort_ || !toPort_)
    {
        setPath(QPainterPath());
        return;
    }

    const QPointF start = fromPort_->anchorScenePos();
    const QPointF end = toPort_->anchorScenePos();
    const QPointF delta = end - start;
    QPainterPath path;
    path.moveTo(start);
    path.cubicTo(
        start + QPointF(delta.x() * 0.5, 0.0),
        end - QPointF(delta.x() * 0.5, 0.0),
        end);
    setPath(path);
}
