#ifndef _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_SIGNAL_ROW_ITEM_H_
#define _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_SIGNAL_ROW_ITEM_H_
#include "RobotExport.h"

#include "ui/canvas/RobotSignalCanvasPortItem.h"

#include <QGraphicsObject>

class QGraphicsSimpleTextItem;
class RobotSignalCanvasPortItem;

class ROBOTDEVICELIBRARY_API RobotSignalCanvasSignalRowItem : public QGraphicsObject
{
    Q_OBJECT

public:
    RobotSignalCanvasSignalRowItem(
        const QString& label,
        RobotSignalCanvasSignalKind kind,
        const QString& objectId,
        QGraphicsItem* parent = nullptr);

    const QString& objectId() const { return objectId_; }
    RobotSignalCanvasSignalKind signalKind() const { return signalKind_; }
    RobotSignalCanvasPortItem* inputPort() const { return inputPort_; }
    RobotSignalCanvasPortItem* outputPort() const { return outputPort_; }

    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

signals:
    void rowEditRequested(RobotSignalCanvasSignalKind kind, const QString& objectId);

protected:
    void mouseDoubleClickEvent(QGraphicsSceneMouseEvent* event) override;

private:
    QString objectId_;
    RobotSignalCanvasSignalKind signalKind_ = RobotSignalCanvasSignalKind::Virtual;
    QGraphicsSimpleTextItem* labelItem_ = nullptr;
    RobotSignalCanvasPortItem* inputPort_ = nullptr;
    RobotSignalCanvasPortItem* outputPort_ = nullptr;
};

#endif
