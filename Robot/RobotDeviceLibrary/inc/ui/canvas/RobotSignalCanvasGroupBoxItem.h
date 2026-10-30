#ifndef _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_GROUP_BOX_ITEM_H_
#define _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_GROUP_BOX_ITEM_H_
#include "RobotExport.h"

#include "ui/canvas/RobotSignalCanvasSignalRowItem.h"

#include <QGraphicsObject>
#include <QVector>

class QGraphicsRectItem;
class QGraphicsSimpleTextItem;

class ROBOTDEVICELIBRARY_API RobotSignalCanvasGroupBoxItem : public QGraphicsObject
{
    Q_OBJECT

public:
    RobotSignalCanvasGroupBoxItem(
        const QString& groupKind,
        const QString& groupId,
        const QString& title,
        QGraphicsItem* parent = nullptr);

    const QString& groupKind() const { return groupKind_; }
    const QString& groupId() const { return groupId_; }

    void addVirtualSignalRow(const QString& virtualId, const QString& label);
    void addPhysicalEndpointRow(const QString& endpointId, const QString& label);
    void finalizeLayout();

    QVector<RobotSignalCanvasSignalRowItem*> rows() const { return rows_; }

    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

signals:
    void groupMoved();

protected:
    QVariant itemChange(GraphicsItemChange change, const QVariant& value) override;

private:
    QString groupKind_;
    QString groupId_;
    QGraphicsRectItem* frame_ = nullptr;
    QGraphicsSimpleTextItem* titleItem_ = nullptr;
    QVector<RobotSignalCanvasSignalRowItem*> rows_;
    double contentHeight_ = 0.0;
};

#endif
