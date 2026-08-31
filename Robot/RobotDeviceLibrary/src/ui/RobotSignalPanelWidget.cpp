#include "ui/RobotSignalPanelWidget.h"
#include "ui/RobotSignalEditDialogs.h"

#include <QBrush>
#include <QColor>
#include <QComboBox>
#include <QHash>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QTreeWidgetItemIterator>
#include <QVBoxLayout>
#include <QUuid>

namespace
{
    QString newId()
    {
        return QUuid::createUuid().toString(QUuid::WithoutBraces);
    }

    void setItemData(QTreeWidgetItem* item, int kind, const QString& id)
    {
        item->setData(0, Qt::UserRole, kind);
        item->setData(0, Qt::UserRole + 1, id);
    }

    int itemKind(const QTreeWidgetItem* item)
    {
        return item ? item->data(0, Qt::UserRole).toInt() : 0;
    }

    QString itemId(const QTreeWidgetItem* item)
    {
        return item ? item->data(0, Qt::UserRole + 1).toString() : QString();
    }
}

RobotSignalPanelWidget::RobotSignalPanelWidget(RobotSignalBindingEngine* engine, QWidget* parent)
    : QWidget(parent)
    , engine_(engine)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(8);

    auto* toolbar = new QHBoxLayout;
    runModeCombo_ = new QComboBox(this);
    runModeCombo_->addItem(tr("仿真"), static_cast<int>(RobotCommRunMode::Simulate));
    runModeCombo_->addItem(tr("影子"), static_cast<int>(RobotCommRunMode::Shadow));
    runModeCombo_->addItem(tr("联控"), static_cast<int>(RobotCommRunMode::Live));

    connectButton_ = new QPushButton(tr("连接全部"), this);
    auto* canvasButton = new QPushButton(tr("打开画板"), this);
    auto* addSessionButton = new QPushButton(tr("+ 通讯"), this);
    auto* addEndpointButton = new QPushButton(tr("+ 物理点"), this);
    auto* addVirtualButton = new QPushButton(tr("+ 虚拟信号"), this);
    auto* refreshVirtualButton = new QPushButton(tr("刷新"), this);

    toolbar->addWidget(new QLabel(tr("模式"), this));
    toolbar->addWidget(runModeCombo_, 1);
    root->addLayout(toolbar);

    auto* toolbar2 = new QHBoxLayout;
    toolbar2->addWidget(connectButton_);
    toolbar2->addWidget(canvasButton);
    toolbar2->addWidget(addSessionButton);
    toolbar2->addWidget(addEndpointButton);
    toolbar2->addWidget(addVirtualButton);
    toolbar2->addWidget(refreshVirtualButton);
    root->addLayout(toolbar2);

    connectionSummaryLabel_ = new QLabel(this);
    connectionSummaryLabel_->setWordWrap(true);
    root->addWidget(connectionSummaryLabel_);

    tree_ = new QTreeWidget(this);
    tree_->setHeaderHidden(true);
    tree_->setColumnCount(1);
    tree_->setIndentation(16);
    root->addWidget(tree_, 1);

    connect(addSessionButton, &QPushButton::clicked, this, &RobotSignalPanelWidget::onAddSession);
    connect(addEndpointButton, &QPushButton::clicked, this, &RobotSignalPanelWidget::onAddEndpoint);
    connect(addVirtualButton, &QPushButton::clicked, this, &RobotSignalPanelWidget::onAddVirtual);
    connect(connectButton_, &QPushButton::clicked, this, &RobotSignalPanelWidget::onConnectAll);
    connect(refreshVirtualButton, &QPushButton::clicked, this, &RobotSignalPanelWidget::onRefreshVirtuals);
    connect(canvasButton, &QPushButton::clicked, this, &RobotSignalPanelWidget::onOpenCanvas);
    connect(runModeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotSignalPanelWidget::onRunModeChanged);
    connect(tree_, &QTreeWidget::itemDoubleClicked, this, &RobotSignalPanelWidget::onTreeItemDoubleClicked);

    if (engine_)
    {
        connect(engine_, &RobotSignalBindingEngine::graphChanged, this, &RobotSignalPanelWidget::onGraphChanged);
        connect(
            engine_,
            &RobotSignalBindingEngine::endpointValueChanged,
            this,
            &RobotSignalPanelWidget::onEndpointValueChanged);
        connect(
            engine_,
            &RobotSignalBindingEngine::endpointValuesBatchChanged,
            this,
            &RobotSignalPanelWidget::onEndpointValuesBatchChanged);
        connect(
            engine_,
            &RobotSignalBindingEngine::sessionConnectionChanged,
            this,
            &RobotSignalPanelWidget::onSessionConnectionChanged);
        connect(
            engine_,
            &RobotSignalBindingEngine::virtualValueChanged,
            this,
            &RobotSignalPanelWidget::onVirtualValueChanged);
        connect(
            engine_,
            &RobotSignalBindingEngine::statusMessage,
            this,
            &RobotSignalPanelWidget::statusMessage);
        runModeCombo_->setCurrentIndex(static_cast<int>(engine_->runMode()));
    }

    rebuildTree();
}

void RobotSignalPanelWidget::setArmCatalogProvider(std::function<void(QStringList*, QStringList*)> provider)
{
    armCatalogProvider_ = std::move(provider);
}

void RobotSignalPanelWidget::refreshFromGraph()
{
    if (!engine_)
    {
        return;
    }
    runModeCombo_->setCurrentIndex(static_cast<int>(engine_->runMode()));
    rebuildTree();
}

void RobotSignalPanelWidget::highlightBinding(const QString& bindingId)
{
    highlightedBindingId_ = bindingId;
    rebuildTree();
}

void RobotSignalPanelWidget::onAddSession()
{
    if (!engine_)
    {
        return;
    }

    RobotSignalGraph graph = engine_->graph();
    RobotCommSession session;
    session.id = newId();
    session.name = tr("PLC-%1").arg(graph.sessions.size() + 1);
    session.driver = QStringLiteral("ModbusTcp");
    session.host = QStringLiteral("127.0.0.1");
    session.port = 502;
    graph.sessions.push_back(session);
    engine_->setGraph(graph);
    editSession(session);
}

void RobotSignalPanelWidget::onAddEndpoint()
{
    if (!engine_)
    {
        return;
    }

    RobotSignalGraph graph = engine_->graph();
    if (graph.sessions.isEmpty())
    {
        emit statusMessage(tr("请先创建通讯会话"));
        return;
    }

    RobotPhysicalEndpoint endpoint;
    endpoint.id = newId();
    endpoint.sessionId = graph.sessions.first().id;
    endpoint.name = tr("点-%1").arg(graph.endpoints.size() + 1);
    endpoint.address = QStringLiteral("100");
    endpoint.pushKey = endpoint.id;
    graph.endpoints.push_back(endpoint);
    engine_->setGraph(graph);
    editEndpoint(endpoint);
}

void RobotSignalPanelWidget::onAddVirtual()
{
    if (!engine_)
    {
        return;
    }

    RobotSignalGraph graph = engine_->graph();
    RobotVirtualSignal signal;
    signal.id = newId();
    signal.name = tr("SIG-%1").arg(graph.virtualSignals.size() + 1);
    signal.origin = RobotVirtualSignalOrigin::Manual;
    signal.syncMode = RobotVirtualSignalSyncMode::Manual;
    signal.dataType = RobotCommDataType::Bool;
    graph.virtualSignals.push_back(signal);
    engine_->setGraph(graph);
    editVirtualSignal(signal);
}

void RobotSignalPanelWidget::onConnectAll()
{
    if (!engine_)
    {
        return;
    }

    QString error;
    engine_->connectAllSessions(&error);
    rebuildTree();
}

void RobotSignalPanelWidget::onRefreshVirtuals()
{
    emit refreshVirtualsRequested();
}

void RobotSignalPanelWidget::onOpenCanvas()
{
    emit openCanvasRequested();
}

void RobotSignalPanelWidget::onRunModeChanged(int index)
{
    if (!engine_)
    {
        return;
    }
    engine_->setRunMode(static_cast<RobotCommRunMode>(runModeCombo_->itemData(index).toInt()));
    engine_->refreshSubscriptions();
    rebuildTree();
}

void RobotSignalPanelWidget::onTreeItemDoubleClicked(QTreeWidgetItem* item, int /*column*/)
{
    editSelectedItem(item);
}

void RobotSignalPanelWidget::editSelectedItem(QTreeWidgetItem* item)
{
    if (!item || !engine_)
    {
        return;
    }

    const int kind = itemKind(item);
    const QString id = itemId(item);
    const RobotSignalGraph& graph = engine_->graph();

    if (kind == KindSession)
    {
        if (const RobotCommSession* session = graph.findSession(id))
        {
            editSession(*session);
        }
    }
    else if (kind == KindEndpoint)
    {
        if (const RobotPhysicalEndpoint* endpoint = graph.findEndpoint(id))
        {
            editEndpoint(*endpoint);
        }
    }
    else if (kind == KindVirtual)
    {
        if (const RobotVirtualSignal* signal = graph.findVirtualSignal(id))
        {
            editVirtualSignal(*signal);
        }
    }
    else if (kind == KindBinding)
    {
        if (const RobotSignalBinding* binding = graph.findBinding(id))
        {
            editBinding(*binding);
        }
    }
}

void RobotSignalPanelWidget::editSession(const RobotCommSession& session)
{
    RobotCommSession edited = session;
    if (!RobotSignalEditDialogs::editCommSession(&edited, this))
    {
        return;
    }
    emit sessionEdited(edited);
}

void RobotSignalPanelWidget::editEndpoint(const RobotPhysicalEndpoint& endpoint)
{
    if (!engine_)
    {
        return;
    }

    QStringList sessionNames;
    QStringList sessionIds;
    for (const RobotCommSession& session : engine_->graph().sessions)
    {
        sessionNames.append(session.name);
        sessionIds.append(session.id);
    }

    RobotPhysicalEndpoint edited = endpoint;
    if (!RobotSignalEditDialogs::editPhysicalEndpoint(&edited, sessionNames, sessionIds, engine_, this))
    {
        return;
    }
    emit endpointEdited(edited);
}

void RobotSignalPanelWidget::editVirtualSignal(const RobotVirtualSignal& signal)
{
    if (!engine_)
    {
        return;
    }

    QStringList armIds;
    QStringList armNames;
    if (armCatalogProvider_)
    {
        armCatalogProvider_(&armIds, &armNames);
    }

    const QVariant currentValue = engine_->cachedObjectValue(signal.id);
    RobotSignalEditDialogs::VirtualSignalEditResult result;
    if (!RobotSignalEditDialogs::editVirtualSignal(
            &result,
            signal,
            currentValue,
            armIds,
            armNames,
            engine_->graph(),
            engine_,
            this))
    {
        return;
    }
    emit virtualSignalEdited(result.signal, result.value, result.valueChanged);
}

void RobotSignalPanelWidget::editBinding(const RobotSignalBinding& binding)
{
    if (!engine_)
    {
        return;
    }

    RobotSignalBinding edited = binding;
    if (!RobotSignalEditDialogs::editSignalBinding(&edited, engine_->graph(), this))
    {
        return;
    }
    emit bindingEdited(edited);
}

void RobotSignalPanelWidget::onGraphChanged()
{
    rebuildTree();
}

void RobotSignalPanelWidget::onSessionConnectionChanged(
    const QString& /*sessionId*/,
    bool /*connected*/,
    const QString& /*errorMessage*/)
{
    rebuildTree();
}

void RobotSignalPanelWidget::onEndpointValueChanged(const QString& endpointId, const QVariant& value)
{
    endpointValues_.insert(endpointId, value);
    updateEndpointItem(endpointId, value);
    updateConnectionSummary();
}

void RobotSignalPanelWidget::onEndpointValuesBatchChanged(const QHash<QString, QVariant>& values)
{
    if (!engine_ || values.isEmpty())
    {
        return;
    }

    for (auto it = values.constBegin(); it != values.constEnd(); ++it)
    {
        endpointValues_.insert(it.key(), it.value());
        updateEndpointItem(it.key(), it.value());
    }
    updateConnectionSummary();
}

void RobotSignalPanelWidget::onVirtualValueChanged(const QString& virtualId, const QVariant& value)
{
    updateVirtualItem(virtualId, value);
}

void RobotSignalPanelWidget::updateVirtualItem(const QString& virtualId, const QVariant& value)
{
    QTreeWidgetItem* item = findVirtualItem(virtualId);
    if (!item || !engine_)
    {
        return;
    }

    const RobotVirtualSignal* signal = engine_->graph().findVirtualSignal(virtualId);
    if (!signal)
    {
        return;
    }

    const RobotSignalBinding* binding = engine_->graph().findBindingForVirtual(signal->id);
    const QString originTag =
        signal->origin == RobotVirtualSignalOrigin::Manual ? tr("[用户]") : tr("[程序]");
    const QString syncTag =
        signal->syncMode == RobotVirtualSignalSyncMode::Auto ? tr("[自动同步]") : tr("[手动同步]");
    const QString bindTag = virtualBindStatusTag(*signal, binding);
    const QString ref = signal->sourceRef.isEmpty() ? QString() : QStringLiteral(" %1").arg(signal->sourceRef);
    const QString valueText = value.isValid() ? formatValue(value) : QStringLiteral("[-]");
    item->setText(0, QStringLiteral("%1 %2%3  %4  Val-%5  %6")
                         .arg(signal->name, originTag, ref, syncTag, valueText, bindTag));
}

QTreeWidgetItem* RobotSignalPanelWidget::findVirtualItem(const QString& virtualId) const
{
    if (!tree_)
    {
        return nullptr;
    }
    QTreeWidgetItemIterator it(tree_);
    while (*it)
    {
        if (itemKind(*it) == KindVirtual && itemId(*it) == virtualId)
        {
            return *it;
        }
        ++it;
    }
    return nullptr;
}

void RobotSignalPanelWidget::updateEndpointItem(const QString& endpointId, const QVariant& value)
{
    QTreeWidgetItem* item = findEndpointItem(endpointId);
    if (!item || !engine_)
    {
        return;
    }

    const RobotPhysicalEndpoint* endpoint = engine_->graph().findEndpoint(endpointId);
    if (!endpoint)
    {
        return;
    }
    const QString statusTag = endpointStatusTag(*endpoint);
    const QString typeText = robotCommDataTypeToString(endpoint->dataType);
    item->setText(0, QStringLiteral("%1  %2  Val-%3  %4")
                         .arg(endpoint->name, typeText, formatValue(value), statusTag));
    applyEndpointItemStyle(item, *endpoint, value.isValid());
}

QString RobotSignalPanelWidget::formatValue(const QVariant& value) const
{
    return robotCommFormatValue(value);
}

QString RobotSignalPanelWidget::sessionStatusTag(const RobotCommSession& session) const
{
    if (!session.enabled)
    {
        return tr("[已禁用]");
    }
    if (!engine_ || engine_->runMode() == RobotCommRunMode::Simulate)
    {
        return tr("[仿真]");
    }
    if (engine_->isSessionConnected(session.id))
    {
        return tr("[已连接]");
    }
    const QString error = engine_->sessionConnectionError(session.id);
    if (!error.isEmpty())
    {
        return tr("[连接失败]");
    }
    return tr("[未连接]");
}

QColor RobotSignalPanelWidget::sessionStatusColor(const RobotCommSession& session) const
{
    if (!session.enabled)
    {
        return QColor(128, 128, 128);
    }
    if (!engine_ || engine_->runMode() == RobotCommRunMode::Simulate)
    {
        return QColor(128, 128, 128);
    }
    if (engine_->isSessionConnected(session.id))
    {
        return QColor(46, 125, 50);
    }
    if (!engine_->sessionConnectionError(session.id).isEmpty())
    {
        return QColor(198, 40, 40);
    }
    return QColor(128, 128, 128);
}

QString RobotSignalPanelWidget::endpointStatusTag(const RobotPhysicalEndpoint& endpoint) const
{
    if (!engine_)
    {
        return tr("[未知]");
    }
    if (engine_->runMode() == RobotCommRunMode::Simulate)
    {
        return tr("[仿真]");
    }
    const RobotCommSession* session = engine_->graph().findSession(endpoint.sessionId);
    if (!session || !session->enabled)
    {
        return tr("[离线]");
    }
    if (!engine_->isSessionConnected(session->id))
    {
        return tr("[离线]");
    }
    if (endpointValues_.value(endpoint.id).isValid())
    {
        return tr("[在线]");
    }
    return tr("[已连接]");
}

QString RobotSignalPanelWidget::virtualBindStatusTag(
    const RobotVirtualSignal& signal,
    const RobotSignalBinding* binding) const
{
    if (!binding)
    {
        return tr("○未绑定");
    }
    if (!engine_ || engine_->runMode() == RobotCommRunMode::Simulate)
    {
        return tr("●已绑定");
    }

    const RobotPhysicalEndpoint* endpoint = engine_->graph().findEndpoint(binding->sourceId);
    if (!endpoint)
    {
        endpoint = engine_->graph().findEndpoint(binding->targetId);
    }
    if (!endpoint)
    {
        return tr("●已绑定");
    }
    const RobotCommSession* session = engine_->graph().findSession(endpoint->sessionId);
    if (!session || !session->enabled || !engine_->isSessionConnected(session->id))
    {
        return tr("●已绑定·离线");
    }
    if (endpointValues_.value(endpoint->id).isValid())
    {
        return tr("●在线");
    }
    return tr("●已绑定");
}

QString RobotSignalPanelWidget::bindingStatusTag(const RobotSignalBinding& binding) const
{
    if (!engine_)
    {
        return tr("[未知]");
    }
    if (engine_->runMode() == RobotCommRunMode::Simulate)
    {
        return tr("[仿真]");
    }

    const RobotPhysicalEndpoint* endpoint = engine_->graph().findEndpoint(binding.sourceId);
    if (!endpoint)
    {
        endpoint = engine_->graph().findEndpoint(binding.targetId);
    }
    if (!endpoint)
    {
        return tr("[已连接]");
    }
    const RobotCommSession* session = engine_->graph().findSession(endpoint->sessionId);
    if (!session || !session->enabled)
    {
        return tr("[离线]");
    }
    if (!engine_->isSessionConnected(session->id))
    {
        return tr("[离线]");
    }
    if (endpointValues_.value(endpoint->id).isValid())
    {
        return tr("[正常]");
    }
    return tr("[已连接]");
}

void RobotSignalPanelWidget::applyEndpointItemStyle(
    QTreeWidgetItem* item,
    const RobotPhysicalEndpoint& endpoint,
    bool hasValue) const
{
    if (!item || !engine_)
    {
        return;
    }
    if (engine_->runMode() == RobotCommRunMode::Simulate)
    {
        item->setForeground(0, QBrush(QColor(128, 128, 128)));
        return;
    }
    const RobotCommSession* session = engine_->graph().findSession(endpoint.sessionId);
    if (session && session->enabled && engine_->isSessionConnected(session->id))
    {
        item->setForeground(0, QBrush(hasValue ? QColor(46, 125, 50) : QColor(21, 101, 192)));
        return;
    }
    item->setForeground(0, QBrush(QColor(128, 128, 128)));
}

void RobotSignalPanelWidget::updateConnectionSummary()
{
    if (!connectionSummaryLabel_ || !engine_)
    {
        return;
    }

    const RobotSignalGraph& graph = engine_->graph();
    if (graph.runMode == RobotCommRunMode::Simulate)
    {
        connectionSummaryLabel_->setText(tr("通讯状态：仿真模式（不连接 PLC）"));
        connectionSummaryLabel_->setStyleSheet(QStringLiteral("color: #808080;"));
        return;
    }

    int enabledCount = 0;
    int connectedCount = 0;
    QStringList failedSessions;
    for (const RobotCommSession& session : graph.sessions)
    {
        if (!session.enabled)
        {
            continue;
        }
        ++enabledCount;
        if (engine_->isSessionConnected(session.id))
        {
            ++connectedCount;
        }
        else
        {
            const QString error = engine_->sessionConnectionError(session.id);
            if (!error.isEmpty())
            {
                failedSessions.append(QStringLiteral("%1 (%2)").arg(session.name, error));
            }
        }
    }

    if (enabledCount == 0)
    {
        connectionSummaryLabel_->setText(tr("通讯状态：无启用的通讯会话"));
        connectionSummaryLabel_->setStyleSheet(QStringLiteral("color: #808080;"));
        return;
    }

    QString summary = tr("通讯状态：%1/%2 会话已连接").arg(connectedCount).arg(enabledCount);
    if (!failedSessions.isEmpty())
    {
        summary += QStringLiteral(" — %1").arg(failedSessions.join(QStringLiteral("; ")));
    }
    connectionSummaryLabel_->setText(summary);

    if (connectedCount == enabledCount)
    {
        connectionSummaryLabel_->setStyleSheet(QStringLiteral("color: #2E7D32;"));
    }
    else if (connectedCount > 0)
    {
        connectionSummaryLabel_->setStyleSheet(QStringLiteral("color: #F57C00;"));
    }
    else
    {
        connectionSummaryLabel_->setStyleSheet(QStringLiteral("color: #C62828;"));
    }
}

QString RobotSignalPanelWidget::sessionSummary(const RobotCommSession& session) const
{
    QString driver = session.driver == QStringLiteral("SiemensS7") ? tr("S7") : tr("Modbus");
    QString role;
    if (session.driver == QStringLiteral("ModbusTcp"))
    {
        role = session.role == RobotCommRole::Server ? tr("服务端") : tr("客户端");
    }
    if (session.role == RobotCommRole::Server)
    {
        return QStringLiteral("%1 (%2·%3 :%4)").arg(session.name, driver, role).arg(session.port);
    }
    return QStringLiteral("%1 (%2·%3 %4:%5)")
        .arg(session.name, driver, role, session.host)
        .arg(session.port);
}

QTreeWidgetItem* RobotSignalPanelWidget::findEndpointItem(const QString& endpointId) const
{
    if (!tree_)
    {
        return nullptr;
    }
    QTreeWidgetItemIterator it(tree_);
    while (*it)
    {
        if (itemKind(*it) == KindEndpoint && itemId(*it) == endpointId)
        {
            return *it;
        }
        ++it;
    }
    return nullptr;
}

void RobotSignalPanelWidget::rebuildTree()
{
    if (!engine_ || !tree_)
    {
        return;
    }

    tree_->clear();
    const RobotSignalGraph& graph = engine_->graph();

    auto* virtualRoot = new QTreeWidgetItem(tree_, {tr("虚拟信号")});
    setItemData(virtualRoot, KindRootVirtual, QString());

    QHash<QString, QTreeWidgetItem*> armItems;
    QHash<QString, QString> armTitles;
    for (const RobotVirtualSignal& signal : graph.virtualSignals)
    {
        const QString armKey = signal.armId.isEmpty() ? QStringLiteral("__unassigned__") : signal.armId;
        if (!armItems.contains(armKey))
        {
            QString title = tr("未分配");
            if (!signal.armId.isEmpty())
            {
                title = signal.sourceRef.section(QStringLiteral(" / "), 0, 0);
                if (title.isEmpty())
                {
                    title = signal.armId;
                }
            }
            armTitles.insert(armKey, title);
            auto* armItem = new QTreeWidgetItem(virtualRoot, {title});
            setItemData(armItem, KindRootVirtual, armKey);
            armItems.insert(armKey, armItem);
        }

        const RobotSignalBinding* binding = graph.findBindingForVirtual(signal.id);
        const QString originTag =
            signal.origin == RobotVirtualSignalOrigin::Manual ? tr("[用户]") : tr("[程序]");
        const QString syncTag =
            signal.syncMode == RobotVirtualSignalSyncMode::Auto ? tr("[自动同步]") : tr("[手动同步]");
        const QString bindTag = virtualBindStatusTag(signal, binding);
        const QString ref = signal.sourceRef.isEmpty() ? QString() : QStringLiteral(" %1").arg(signal.sourceRef);
        const QVariant value = engine_->cachedObjectValue(signal.id);
        const QString valueText = value.isValid() ? formatValue(value) : QStringLiteral("[-]");
        auto* item = new QTreeWidgetItem(
            armItems.value(armKey),
            {QStringLiteral("%1 %2%3  %4  Val-%5  %6")
                 .arg(signal.name, originTag, ref, syncTag, valueText, bindTag)});
        setItemData(item, KindVirtual, signal.id);
        if (binding)
        {
            const QString bindingTag = bindingStatusTag(*binding);
            if (bindingTag == tr("[正常]"))
            {
                item->setForeground(0, QBrush(QColor(46, 125, 50)));
            }
            else if (bindingTag == tr("[离线]") || bindingTag == tr("[端点缺失]"))
            {
                item->setForeground(0, QBrush(QColor(198, 40, 40)));
            }
            else
            {
                item->setForeground(0, QBrush(QColor(21, 101, 192)));
            }
        }
        if (binding && binding->id == highlightedBindingId_)
        {
            item->setSelected(true);
        }
    }
    virtualRoot->setExpanded(true);

    auto* physicalRoot = new QTreeWidgetItem(tree_, {tr("物理设备")});
    setItemData(physicalRoot, KindRootPhysical, QString());
    for (const RobotCommSession& session : graph.sessions)
    {
        const QString statusTag = sessionStatusTag(session);
        auto* sessionItem = new QTreeWidgetItem(
            physicalRoot,
            {QStringLiteral("%1  %2").arg(sessionSummary(session), statusTag)});
        setItemData(sessionItem, KindSession, session.id);
        sessionItem->setForeground(0, QBrush(sessionStatusColor(session)));
        const QString connectionError = engine_->sessionConnectionError(session.id);
        if (!connectionError.isEmpty())
        {
            sessionItem->setToolTip(0, connectionError);
        }

        for (const RobotPhysicalEndpoint& endpoint : graph.endpoints)
        {
            if (endpoint.sessionId != session.id)
            {
                continue;
            }
            const QVariant value = endpointValues_.value(endpoint.id);
            const QString valueText =
                value.isValid() ? formatValue(value) : QStringLiteral("[-]");
            const QString endpointTag = endpointStatusTag(endpoint);
            auto* endpointItem = new QTreeWidgetItem(
                sessionItem,
                {QStringLiteral("%1  %2  Val-%3  %4")
                     .arg(endpoint.name, robotCommDataTypeToString(endpoint.dataType), valueText, endpointTag)});
            setItemData(endpointItem, KindEndpoint, endpoint.id);
            applyEndpointItemStyle(endpointItem, endpoint, value.isValid());
        }
        sessionItem->setExpanded(true);
    }
    physicalRoot->setExpanded(true);

    auto* bindingRoot = new QTreeWidgetItem(tree_, {tr("绑定")});
    setItemData(bindingRoot, KindRootBinding, QString());
    for (const RobotSignalBinding& binding : graph.bindings)
    {
        const QString statusTag = bindingStatusTag(binding);
        const QString text = QStringLiteral("%1 → %2  %3")
                                 .arg(graph.objectDisplayName(binding.sourceId),
                                      graph.objectDisplayName(binding.targetId),
                                      statusTag);
        auto* item = new QTreeWidgetItem(bindingRoot, {text});
        setItemData(item, KindBinding, binding.id);
        if (statusTag == tr("[正常]"))
        {
            item->setForeground(0, QBrush(QColor(46, 125, 50)));
        }
        else if (statusTag == tr("[离线]") || statusTag == tr("[端点缺失]"))
        {
            item->setForeground(0, QBrush(QColor(198, 40, 40)));
        }
        else if (statusTag == tr("[已连接]"))
        {
            item->setForeground(0, QBrush(QColor(21, 101, 192)));
        }
        if (binding.id == highlightedBindingId_)
        {
            item->setSelected(true);
            bindingRoot->setExpanded(true);
        }
    }
    bindingRoot->setExpanded(true);
    updateConnectionSummary();
}
