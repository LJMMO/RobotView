#ifndef _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_DIALOG_H_
#define _ROBOTDEVICELIBRARY_SIGNAL_CANVAS_DIALOG_H_
#include "RobotExport.h"

#include "comm/RobotSignalBindingEngine.h"

#include "ui/canvas/RobotSignalCanvasPortItem.h"

#include <QDialog>
#include <QHash>
#include <QPointer>
#include <QTimer>
#include <QVariant>
#include <QVector>

#include <functional>

class QGraphicsLineItem;
class QGraphicsScene;
class QGraphicsView;
class RobotSignalCanvasGroupBoxItem;
class RobotSignalCanvasPortItem;
class RobotSignalCanvasWireItem;

class ROBOTDEVICELIBRARY_API RobotSignalCanvasDialog : public QDialog
{
    Q_OBJECT

public:
    struct ArmCatalogEntry
    {
        QString id;
        QString name;
    };

    explicit RobotSignalCanvasDialog(RobotSignalBindingEngine* engine, QWidget* parent = nullptr);

    void setArmCatalogProvider(std::function<QVector<ArmCatalogEntry>()> provider);
    void highlightBinding(const QString& bindingId);
    void refreshFromGraph();

signals:
    void sessionEdited(const RobotCommSession& session);
    void endpointEdited(const RobotPhysicalEndpoint& endpoint);
    void bindingEdited(const RobotSignalBinding& binding);
    void virtualSignalEdited(const RobotVirtualSignal& signal, const QVariant& value, bool valueChanged);

protected:
    void closeEvent(QCloseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private slots:
    void onGraphChanged();
    void onGroupMoved();
    void onWireDragStarted(RobotSignalCanvasPortItem* port);
    void scheduleLayoutSave();

private:
    void onWireDragMoved(const QPointF& scenePos);
    void onWireDragFinished(RobotSignalCanvasPortItem* port);
    void rebuildScene();
    void saveLayout();
    QPointF layoutPosition(const QString& objectId, const QString& kind, const QPointF& fallback) const;
    void createBindingBetweenPorts(RobotSignalCanvasPortItem* fromPort, RobotSignalCanvasPortItem* toPort);
    void removeSelectedBinding();
    void updateAllWires();
    void registerPort(RobotSignalCanvasPortItem* port);
    void onRowEditRequested(RobotSignalCanvasSignalKind kind, const QString& objectId);
    QString armTitleForId(const QString& armId) const;
    RobotSignalCanvasPortItem* virtualOutputPort(const QString& virtualId) const;
    RobotSignalCanvasPortItem* virtualInputPort(const QString& virtualId) const;
    RobotSignalCanvasPortItem* physicalInputPort(const QString& endpointId) const;
    RobotSignalCanvasPortItem* physicalOutputPort(const QString& endpointId) const;

    RobotSignalBindingEngine* engine_ = nullptr;
    QGraphicsView* view_ = nullptr;
    QGraphicsScene* scene_ = nullptr;
    QVector<RobotSignalCanvasGroupBoxItem*> groupBoxes_;
    QVector<RobotSignalCanvasWireItem*> wireItems_;
    QHash<QString, RobotSignalCanvasPortItem*> virtualOutputPorts_;
    QHash<QString, RobotSignalCanvasPortItem*> virtualInputPorts_;
    QHash<QString, RobotSignalCanvasPortItem*> physicalInputPorts_;
    QHash<QString, RobotSignalCanvasPortItem*> physicalOutputPorts_;
    QPointer<RobotSignalCanvasPortItem> wireDragFromPort_;
    QGraphicsLineItem* rubberBandLine_ = nullptr;
    QString highlightedBindingId_;
    QTimer layoutSaveTimer_;
    std::function<QVector<ArmCatalogEntry>()> armCatalogProvider_;
};

#endif
