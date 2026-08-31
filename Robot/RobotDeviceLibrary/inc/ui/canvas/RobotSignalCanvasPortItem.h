#ifndef _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_PORT_ITEM_H_
#define _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_PORT_ITEM_H_
#include "RobotExport.h"

#include <QGraphicsObject>

enum class RobotSignalCanvasPortSide
{
    Input = 0,
    Output = 1
};

enum class RobotSignalCanvasSignalKind
{
    Virtual = 0,
    Physical = 1
};

class ROBOTDEVICELIBRARY_API RobotSignalCanvasPortItem : public QGraphicsObject
{
    Q_OBJECT

public:
    RobotSignalCanvasPortItem(
        RobotSignalCanvasPortSide side,
        RobotSignalCanvasSignalKind kind,
        const QString& objectId,
        QGraphicsItem* parent = nullptr);

    RobotSignalCanvasPortSide side() const { return side_; }
    RobotSignalCanvasSignalKind signalKind() const { return signalKind_; }
    const QString& objectId() const { return objectId_; }

    QPointF anchorScenePos() const;
    bool acceptsWireFrom(const RobotSignalCanvasPortItem* other) const;

    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

signals:
    void wireDragStarted(RobotSignalCanvasPortItem* port);

protected:
    void mousePressEvent(QGraphicsSceneMouseEvent* event) override;

private:
    RobotSignalCanvasPortSide side_ = RobotSignalCanvasPortSide::Input;
    RobotSignalCanvasSignalKind signalKind_ = RobotSignalCanvasSignalKind::Virtual;
    QString objectId_;
};

#endif
