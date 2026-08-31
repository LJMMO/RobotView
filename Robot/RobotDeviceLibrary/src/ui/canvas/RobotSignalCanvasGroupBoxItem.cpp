#include "ui/canvas/RobotSignalCanvasGroupBoxItem.h"

#include "ui/canvas/RobotSignalCanvasMetrics.h"

#include <QGraphicsRectItem>
#include <QGraphicsSimpleTextItem>
#include <QPainter>

RobotSignalCanvasGroupBoxItem::RobotSignalCanvasGroupBoxItem(
    const QString& groupKind,
    const QString& groupId,
    const QString& title,
    QGraphicsItem* parent)
    : QGraphicsObject(parent)
    , groupKind_(groupKind)
    , groupId_(groupId)
{
    setFlag(QGraphicsItem::ItemIsMovable, true);
    setFlag(QGraphicsItem::ItemIsSelectable, true);
    setFlag(QGraphicsItem::ItemSendsGeometryChanges, true);

    frame_ = new QGraphicsRectItem(this);
    titleItem_ = new QGraphicsSimpleTextItem(title, this);
    titleItem_->setPos(RobotSignalCanvasMetrics::kGroupPadding, 4.0);
}

void RobotSignalCanvasGroupBoxItem::addVirtualSignalRow(const QString& virtualId, const QString& label)
{
    auto* row = new RobotSignalCanvasSignalRowItem(
        label,
        RobotSignalCanvasSignalKind::Virtual,
        virtualId,
        this);
    rows_.push_back(row);
}

void RobotSignalCanvasGroupBoxItem::addPhysicalEndpointRow(const QString& endpointId, const QString& label)
{
    auto* row = new RobotSignalCanvasSignalRowItem(
        label,
        RobotSignalCanvasSignalKind::Physical,
        endpointId,
        this);
    rows_.push_back(row);
}

void RobotSignalCanvasGroupBoxItem::finalizeLayout()
{
    double y = RobotSignalCanvasMetrics::kTitleHeight;
    for (RobotSignalCanvasSignalRowItem* row : rows_)
    {
        if (!row)
        {
            continue;
        }
        row->setPos(RobotSignalCanvasMetrics::kGroupPadding, y);
        y += RobotSignalCanvasMetrics::kRowHeight;
    }
    contentHeight_ = y + RobotSignalCanvasMetrics::kGroupPadding;

    const double width = RobotSignalCanvasMetrics::kGroupWidth;
    frame_->setRect(0.0, 0.0, width, contentHeight_);
    frame_->setPen(QPen(Qt::darkGray, 1.5));
    const QColor fill = groupKind_ == QStringLiteral("armGroup") ? QColor(230, 240, 255) : QColor(230, 255, 230);
    frame_->setBrush(fill);
}

QRectF RobotSignalCanvasGroupBoxItem::boundingRect() const
{
    return QRectF(
        0.0,
        0.0,
        RobotSignalCanvasMetrics::kGroupWidth,
        qMax(contentHeight_, RobotSignalCanvasMetrics::kTitleHeight));
}

void RobotSignalCanvasGroupBoxItem::paint(
    QPainter* painter,
    const QStyleOptionGraphicsItem* option,
    QWidget* widget)
{
    Q_UNUSED(painter)
    Q_UNUSED(option)
    Q_UNUSED(widget)
}

QVariant RobotSignalCanvasGroupBoxItem::itemChange(GraphicsItemChange change, const QVariant& value)
{
    if (change == QGraphicsItem::ItemPositionHasChanged)
    {
        emit groupMoved();
    }
    return QGraphicsObject::itemChange(change, value);
}
