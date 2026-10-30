#ifndef _ROBOTDEVICELIBRARY_SIGNAL_PANEL_H_
#define _ROBOTDEVICELIBRARY_SIGNAL_PANEL_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"
#include "comm/RobotSignalBindingEngine.h"

#include <functional>

#include <QColor>
#include <QHash>
#include <QVariant>
#include <QWidget>

class QComboBox;
class QLabel;
class QPushButton;
class QTreeWidget;
class QTreeWidgetItem;

class ROBOTDEVICELIBRARY_API RobotSignalPanelWidget : public QWidget
{
    Q_OBJECT

public:
    explicit RobotSignalPanelWidget(RobotSignalBindingEngine* engine, QWidget* parent = nullptr);

    void refreshFromGraph();
    void highlightBinding(const QString& bindingId);
    void setArmCatalogProvider(std::function<void(QStringList*, QStringList*)> provider);

signals:
    void sessionEdited(const RobotCommSession& session);
    void endpointEdited(const RobotPhysicalEndpoint& endpoint);
    void bindingEdited(const RobotSignalBinding& binding);
    void virtualSignalEdited(const RobotVirtualSignal& signal, const QVariant& value, bool valueChanged);
    void openCanvasRequested();
    void refreshVirtualsRequested();
    void statusMessage(const QString& message);

private slots:
    void onAddSession();
    void onAddEndpoint();
    void onAddVirtual();
    void onConnectAll();
    void onRefreshVirtuals();
    void onOpenCanvas();
    void onRunModeChanged(int index);
    void onTreeItemDoubleClicked(QTreeWidgetItem* item, int column);
    void onGraphChanged();
    void editSelectedItem(QTreeWidgetItem* item);
    void editSession(const RobotCommSession& session);
    void editEndpoint(const RobotPhysicalEndpoint& endpoint);
    void editVirtualSignal(const RobotVirtualSignal& signal);
    void editBinding(const RobotSignalBinding& binding);
    void onSessionConnectionChanged(
        const QString& sessionId,
        bool connected,
        const QString& errorMessage);
    void onEndpointValueChanged(const QString& endpointId, const QVariant& value);
    void onEndpointValuesBatchChanged(const QHash<QString, QVariant>& values);
    void onVirtualValueChanged(const QString& virtualId, const QVariant& value);

private:
    enum ItemKind
    {
        KindRootVirtual = 1,
        KindRootPhysical = 2,
        KindRootBinding = 3,
        KindSession = 10,
        KindEndpoint = 11,
        KindVirtual = 12,
        KindBinding = 13
    };

    void rebuildTree();
    void updateConnectionSummary();
    QTreeWidgetItem* findEndpointItem(const QString& endpointId) const;
    QTreeWidgetItem* findVirtualItem(const QString& virtualId) const;
    void updateVirtualItem(const QString& virtualId, const QVariant& value);
    QString formatValue(const QVariant& value) const;
    QString sessionSummary(const RobotCommSession& session) const;
    QString sessionStatusTag(const RobotCommSession& session) const;
    QColor sessionStatusColor(const RobotCommSession& session) const;
    QString endpointStatusTag(const RobotPhysicalEndpoint& endpoint) const;
    QString virtualBindStatusTag(
        const RobotVirtualSignal& signal,
        const RobotSignalBinding* binding) const;
    QString bindingStatusTag(const RobotSignalBinding& binding) const;
    void applyEndpointItemStyle(
        QTreeWidgetItem* item,
        const RobotPhysicalEndpoint& endpoint,
        bool hasValue) const;
    void updateEndpointItem(const QString& endpointId, const QVariant& value);

    RobotSignalBindingEngine* engine_ = nullptr;
    QComboBox* runModeCombo_ = nullptr;
    QPushButton* connectButton_ = nullptr;
    QLabel* connectionSummaryLabel_ = nullptr;
    QTreeWidget* tree_ = nullptr;
    QHash<QString, QVariant> endpointValues_;
    QString highlightedBindingId_;
    std::function<void(QStringList*, QStringList*)> armCatalogProvider_;
};

#endif // _ROBOTDEVICELIBRARY_SIGNAL_PANEL_H_
