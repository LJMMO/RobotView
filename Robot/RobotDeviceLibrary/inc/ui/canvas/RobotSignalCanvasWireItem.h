#ifndef _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_WIRE_ITEM_H_
#define _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_WIRE_ITEM_H_
#include "RobotExport.h"

#include <QGraphicsPathItem>
#include <QPointer>

class RobotSignalCanvasPortItem;

class ROBOTDEVICELIBRARY_API RobotSignalCanvasWireItem : public QGraphicsPathItem
{
public:
    RobotSignalCanvasWireItem(
        const QString& bindingId,
        RobotSignalCanvasPortItem* fromPort,
        RobotSignalCanvasPortItem* toPort,
        QGraphicsItem* parent = nullptr);

    const QString& bindingId() const { return bindingId_; }
    void updatePath();

private:
    QString bindingId_;
    QPointer<RobotSignalCanvasPortItem> fromPort_;
    QPointer<RobotSignalCanvasPortItem> toPort_;
};

#endif
