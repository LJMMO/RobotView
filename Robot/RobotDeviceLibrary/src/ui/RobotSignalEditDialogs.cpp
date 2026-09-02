#include "ui/RobotSignalEditDialogs.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QSpinBox>
#include <QTextEdit>
#include <QVBoxLayout>
namespace
{
QLabel* fieldLabel(const QString& text, QWidget* parent)
{
    auto* label = new QLabel(text, parent);
    return label;
}

void updateModbusSessionFieldsVisibility(
    QComboBox* driverCombo,
    QComboBox* roleCombo,
    QWidget* roleRow,
    QWidget* hostRow,
    QLabel* hostLabel,
    QLabel* portLabel,
    QLabel* plcLabel,
    QComboBox* plcCombo,
    QLineEdit* hostEdit)
{
    const QString driver = driverCombo->currentData().toString();
    const bool isModbus = driver == QStringLiteral("ModbusTcp");
    const bool isServer = roleCombo->currentData().toInt() == static_cast<int>(RobotCommRole::Server);

    roleRow->setVisible(isModbus);
    plcLabel->setVisible(!isModbus);
    plcCombo->setVisible(!isModbus);
    hostLabel->setVisible(isModbus ? !isServer : true);
    hostRow->setVisible(isModbus ? !isServer : true);
    if (portLabel)
    {
        portLabel->setText(isModbus && isServer ? QObject::tr("监听端口") : QObject::tr("端口"));
    }
    if (isModbus && isServer && hostEdit->text().isEmpty())
    {
        hostEdit->setText(QStringLiteral("0.0.0.0"));
    }
}

QVariant firstScalar(const QVariant& value)
{
    if (value.type() == QVariant::List)
    {
        const QVariantList items = value.toList();
        return items.isEmpty() ? QVariant() : items.first();
    }
    return value;
}

void applyScalarToEditors(const QVariant& value, QCheckBox* boolCheck, QSpinBox* intSpin)
{
    const QVariant scalar = firstScalar(value);
    if (!scalar.isValid())
    {
        return;
    }
    boolCheck->setChecked(scalar.type() == QVariant::Bool ? scalar.toBool() : scalar.toInt() != 0);
    intSpin->setValue(scalar.toInt());
}

void setValLabel(QLabel* label, const QVariant& value)
{
    label->setText(QStringLiteral("Val-%1").arg(robotCommFormatValue(value)));
}
} // namespace

bool RobotSignalEditDialogs::editCommSession(RobotCommSession* session, QWidget* parent)
{
    if (!session)
    {
        return false;
    }

    QDialog dialog(parent);
    dialog.setWindowTitle(QObject::tr("编辑通讯会话"));
    dialog.setModal(true);

    auto* root = new QVBoxLayout(&dialog);
    auto* formHost = new QWidget(&dialog);
    auto* form = new QFormLayout(formHost);

    auto* nameEdit = new QLineEdit(formHost);
    auto* driverCombo = new QComboBox(formHost);
    driverCombo->addItem(QStringLiteral("Modbus TCP"), QStringLiteral("ModbusTcp"));
    driverCombo->addItem(QStringLiteral("Siemens S7"), QStringLiteral("SiemensS7"));
    auto* roleCombo = new QComboBox(formHost);
    roleCombo->addItem(QObject::tr("客户端"), static_cast<int>(RobotCommRole::Client));
    roleCombo->addItem(QObject::tr("服务端"), static_cast<int>(RobotCommRole::Server));
    auto* hostEdit = new QLineEdit(formHost);
    auto* hostRow = new QWidget(formHost);
    auto* hostLayout = new QHBoxLayout(hostRow);
    hostLayout->setContentsMargins(0, 0, 0, 0);
    hostLayout->addWidget(hostEdit);
    auto* portSpin = new QSpinBox(formHost);
    portSpin->setRange(1, 65535);
    auto* unitSpin = new QSpinBox(formHost);
    unitSpin->setRange(0, 255);
    auto* plcCombo = new QComboBox(formHost);
    plcCombo->addItems(
        {QStringLiteral("S1200"), QStringLiteral("S1500"), QStringLiteral("S300"), QStringLiteral("S400"), QStringLiteral("S200")});
    auto* roleLabel = fieldLabel(QObject::tr("角色"), formHost);
    auto* hostLabel = fieldLabel(QObject::tr("主机"), formHost);
    auto* portLabel = fieldLabel(QObject::tr("端口"), formHost);
    auto* plcLabel = fieldLabel(QObject::tr("PLC 类型"), formHost);
    auto* roleRow = roleCombo;

    form->addRow(fieldLabel(QObject::tr("名称"), formHost), nameEdit);
    form->addRow(fieldLabel(QObject::tr("驱动"), formHost), driverCombo);
    form->addRow(roleLabel, roleRow);
    form->addRow(hostLabel, hostRow);
    form->addRow(portLabel, portSpin);
    form->addRow(fieldLabel(QObject::tr("站号"), formHost), unitSpin);
    form->addRow(plcLabel, plcCombo);
    root->addWidget(formHost);

    nameEdit->setText(session->name);
    const int driverIndex = driverCombo->findData(session->driver);
    driverCombo->setCurrentIndex(driverIndex >= 0 ? driverIndex : 0);
    roleCombo->setCurrentIndex(session->role == RobotCommRole::Server ? 1 : 0);
    hostEdit->setText(session->host);
    portSpin->setValue(session->port > 0 ? session->port : 502);
    unitSpin->setValue(session->unitId);
    const int plcIndex = plcCombo->findText(session->plcType);
    plcCombo->setCurrentIndex(plcIndex >= 0 ? plcIndex : 0);

    const auto refreshVisibility = [&]() {
        updateModbusSessionFieldsVisibility(
            driverCombo,
            roleCombo,
            roleRow,
            hostRow,
            hostLabel,
            portLabel,
            plcLabel,
            plcCombo,
            hostEdit);
    };
    refreshVisibility();
    QObject::connect(driverCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dialog, refreshVisibility);
    QObject::connect(roleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dialog, refreshVisibility);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    root->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    if (dialog.exec() != QDialog::Accepted)
    {
        return false;
    }

    session->name = nameEdit->text().trimmed();
    session->driver = driverCombo->currentData().toString();
    session->role = static_cast<RobotCommRole>(roleCombo->currentData().toInt());
    session->host = hostEdit->text().trimmed();
    session->port = portSpin->value();
    session->unitId = static_cast<quint8>(unitSpin->value());
    session->plcType = plcCombo->currentText();
    return true;
}

bool RobotSignalEditDialogs::editPhysicalEndpoint(
    RobotPhysicalEndpoint* endpoint,
    const QStringList& sessionNames,
    const QStringList& sessionIds,
    RobotSignalBindingEngine* engine,
    QWidget* parent)
{
    if (!endpoint)
    {
        return false;
    }

    QDialog dialog(parent);
    dialog.setWindowTitle(QObject::tr("编辑物理点"));
    dialog.setModal(true);

    auto* root = new QVBoxLayout(&dialog);
    auto* formHost = new QWidget(&dialog);
    auto* form = new QFormLayout(formHost);

    auto* nameEdit = new QLineEdit(formHost);
    auto* sessionCombo = new QComboBox(formHost);
    sessionCombo->addItems(sessionNames);
    auto* accessRow = new QWidget(formHost);
    auto* accessLayout = new QHBoxLayout(accessRow);
    accessLayout->setContentsMargins(0, 0, 0, 0);
    auto* singleRadio = new QRadioButton(QObject::tr("单独"), accessRow);
    auto* batchRadio = new QRadioButton(QObject::tr("批量"), accessRow);
    accessLayout->addWidget(singleRadio);
    accessLayout->addWidget(batchRadio);
    accessLayout->addStretch();
    auto* addressEdit = new QLineEdit(formHost);
    addressEdit->setPlaceholderText(QObject::tr("起始地址，如 100"));
    auto* addressEndEdit = new QLineEdit(formHost);
    addressEndEdit->setPlaceholderText(QObject::tr("终止地址，如 110"));
    auto* addressEndLabel = fieldLabel(QObject::tr("终止位"), formHost);
    auto* typeCombo = new QComboBox(formHost);
    typeCombo->addItem(QStringLiteral("bool"), QStringLiteral("bool"));
    typeCombo->addItem(QStringLiteral("int"), QStringLiteral("int"));
    auto* modbusAreaCombo = new QComboBox(formHost);
    modbusAreaCombo->addItem(QObject::tr("自动"), QStringLiteral("auto"));
    modbusAreaCombo->addItem(QObject::tr("线圈"), QStringLiteral("coil"));
    modbusAreaCombo->addItem(QObject::tr("保持寄存器"), QStringLiteral("holdingRegister"));
    modbusAreaCombo->addItem(QObject::tr("输入寄存器"), QStringLiteral("inputRegister"));
    modbusAreaCombo->addItem(QObject::tr("离散输入"), QStringLiteral("discreteInput"));
    auto* pollSpin = new QSpinBox(formHost);
    pollSpin->setRange(20, 60000);
    pollSpin->setSuffix(QObject::tr(" ms"));
    auto* boolValueCheck = new QCheckBox(QObject::tr("True / 1"), formHost);
    auto* intValueSpin = new QSpinBox(formHost);
    intValueSpin->setRange(-32768, 32767);
    auto* valueHost = new QWidget(formHost);
    auto* valueLayout = new QVBoxLayout(valueHost);
    valueLayout->setContentsMargins(0, 0, 0, 0);
    valueLayout->addWidget(boolValueCheck);
    valueLayout->addWidget(intValueSpin);
    auto* valLabel = new QLabel(QStringLiteral("Val-[-]"), formHost);
    valLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    auto* ioHint = new QLabel(formHost);
    ioHint->setWordWrap(true);
    ioHint->setStyleSheet(QStringLiteral("color: #1565C0;"));

    form->addRow(fieldLabel(QObject::tr("名称"), formHost), nameEdit);
    form->addRow(fieldLabel(QObject::tr("会话"), formHost), sessionCombo);
    form->addRow(fieldLabel(QObject::tr("访问"), formHost), accessRow);
    form->addRow(fieldLabel(QObject::tr("起始位"), formHost), addressEdit);
    form->addRow(addressEndLabel, addressEndEdit);
    form->addRow(fieldLabel(QObject::tr("类型"), formHost), typeCombo);
    form->addRow(fieldLabel(QObject::tr("Modbus区"), formHost), modbusAreaCombo);
    form->addRow(fieldLabel(QObject::tr("轮询"), formHost), pollSpin);
    form->addRow(fieldLabel(QObject::tr("写入值"), formHost), valueHost);
    form->addRow(QString(), valLabel);
    root->addWidget(formHost);
    root->addWidget(ioHint);

    auto* ioRow = new QWidget(&dialog);
    auto* ioLayout = new QHBoxLayout(ioRow);
    ioLayout->setContentsMargins(0, 0, 0, 0);
    auto* readButton = new QPushButton(QObject::tr("读取"), ioRow);
    auto* writeButton = new QPushButton(QObject::tr("写入"), ioRow);
    ioLayout->addWidget(readButton);
    ioLayout->addWidget(writeButton);
    ioLayout->addStretch();
    root->addWidget(ioRow);

    nameEdit->setText(endpoint->name);
    const int sessionIndex = sessionIds.indexOf(endpoint->sessionId);
    sessionCombo->setCurrentIndex(sessionIndex >= 0 ? sessionIndex : 0);
    addressEdit->setText(endpoint->address);
    addressEndEdit->setText(endpoint->addressEnd);
    if (endpoint->isBatch())
    {
        batchRadio->setChecked(true);
    }
    else
    {
        singleRadio->setChecked(true);
    }
    const int typeIndex = typeCombo->findData(robotCommDataTypeToString(endpoint->dataType));
    typeCombo->setCurrentIndex(typeIndex >= 0 ? typeIndex : 1);
    const int areaIndex = modbusAreaCombo->findData(robotCommModbusAreaToString(endpoint->modbusArea));
    modbusAreaCombo->setCurrentIndex(areaIndex >= 0 ? areaIndex : 0);
    pollSpin->setValue(endpoint->pollMs > 0 ? endpoint->pollMs : 200);

    const auto currentType = [&]() {
        return robotCommDataTypeFromString(typeCombo->currentData().toString());
    };
    const auto currentScalar = [&]() -> QVariant {
        return currentType() == RobotCommDataType::Bool
                   ? QVariant(boolValueCheck->isChecked())
                   : QVariant(intValueSpin->value());
    };
    const auto currentLiveEndpoint = [&]() {
        RobotPhysicalEndpoint live = *endpoint;
        live.name = nameEdit->text().trimmed();
        const int selectedSessionIndex = sessionCombo->currentIndex();
        if (selectedSessionIndex >= 0 && selectedSessionIndex < sessionIds.size())
        {
            live.sessionId = sessionIds.at(selectedSessionIndex);
        }
        live.address = addressEdit->text().trimmed();
        live.addressEnd = batchRadio->isChecked() ? addressEndEdit->text().trimmed() : QString();
        live.dataType = currentType();
        live.modbusArea = robotCommModbusAreaFromString(modbusAreaCombo->currentData().toString());
        live.pollMs = pollSpin->value();
        return live;
    };
    const auto refreshAccessUi = [&]() {
        const bool batch = batchRadio->isChecked();
        addressEndLabel->setVisible(batch);
        addressEndEdit->setVisible(batch);
        ioHint->setText(
            batch ? QObject::tr("批量：起始位到终止位一次读写，写入值填入区间内每一位。")
                  : QObject::tr("单独：只读写起始位对应的一个点。"));
        ioHint->setStyleSheet(QStringLiteral("color: #1565C0;"));
    };
    const auto refreshValueEditors = [&]() {
        const bool isBool = currentType() == RobotCommDataType::Bool;
        boolValueCheck->setVisible(isBool);
        intValueSpin->setVisible(!isBool);
    };

    if (engine)
    {
        const QVariant cached = engine->cachedObjectValue(endpoint->id);
        applyScalarToEditors(cached, boolValueCheck, intValueSpin);
        setValLabel(valLabel, cached);
    }

    refreshAccessUi();
    refreshValueEditors();
    QObject::connect(singleRadio, &QRadioButton::toggled, &dialog, refreshAccessUi);
    QObject::connect(typeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dialog, refreshValueEditors);

    const bool ioEnabled = engine != nullptr;
    readButton->setEnabled(ioEnabled);
    writeButton->setEnabled(ioEnabled);

    QObject::connect(readButton, &QPushButton::clicked, &dialog, [&]() {
        if (!engine)
        {
            return;
        }
        const RobotPhysicalEndpoint live = currentLiveEndpoint();
        if (live.isBatch() && live.addressEnd.trimmed().isEmpty())
        {
            ioHint->setStyleSheet(QStringLiteral("color: #C62828;"));
            ioHint->setText(QObject::tr("批量读取需要填写终止位。"));
            return;
        }
        readButton->setEnabled(false);
        writeButton->setEnabled(false);
        ioHint->setStyleSheet(QString());
        ioHint->setText(QObject::tr("正在读取…"));
        engine->readPhysicalLiveAsync(live, [&](bool ok, const QVariant& value, const QString& error) {
            readButton->setEnabled(true);
            writeButton->setEnabled(true);
            if (!ok)
            {
                ioHint->setStyleSheet(QStringLiteral("color: #C62828;"));
                ioHint->setText(error.isEmpty() ? QObject::tr("读取失败") : error);
                return;
            }
            applyScalarToEditors(value, boolValueCheck, intValueSpin);
            setValLabel(valLabel, value);
            ioHint->setStyleSheet(QStringLiteral("color: #2E7D32;"));
            ioHint->setText(QObject::tr("已读取 %1").arg(valLabel->text()));
        });
    });
    QObject::connect(writeButton, &QPushButton::clicked, &dialog, [&]() {
        if (!engine)
        {
            return;
        }
        const RobotPhysicalEndpoint live = currentLiveEndpoint();
        if (live.isBatch() && live.addressEnd.trimmed().isEmpty())
        {
            ioHint->setStyleSheet(QStringLiteral("color: #C62828;"));
            ioHint->setText(QObject::tr("批量写入需要填写终止位。"));
            return;
        }
        readButton->setEnabled(false);
        writeButton->setEnabled(false);
        ioHint->setStyleSheet(QString());
        ioHint->setText(QObject::tr("正在写入…"));
        engine->writePhysicalLiveAsync(live, currentScalar(), [&](bool ok, const QString& error) {
            readButton->setEnabled(true);
            writeButton->setEnabled(true);
            if (!ok)
            {
                ioHint->setStyleSheet(QStringLiteral("color: #C62828;"));
                ioHint->setText(error.isEmpty() ? QObject::tr("写入失败") : error);
                return;
            }
            const QVariant filled = robotCommFillValue(live.dataType, live.quantity(), currentScalar());
            applyScalarToEditors(filled, boolValueCheck, intValueSpin);
            setValLabel(valLabel, filled);
            ioHint->setStyleSheet(QStringLiteral("color: #2E7D32;"));
            ioHint->setText(QObject::tr("已写入 %1").arg(valLabel->text()));
        });
    });

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    root->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    if (dialog.exec() != QDialog::Accepted)
    {
        return false;
    }

    *endpoint = currentLiveEndpoint();
    if (endpoint->pushKey.isEmpty())
    {
        endpoint->pushKey = endpoint->id;
    }
    return true;
}

bool RobotSignalEditDialogs::editVirtualSignal(
    VirtualSignalEditResult* result,
    const RobotVirtualSignal& signal,
    const QVariant& currentValue,
    const QStringList& armIds,
    const QStringList& armNames,
    const RobotSignalGraph& graph,
    RobotSignalBindingEngine* engine,
    QWidget* parent)
{
    if (!result)
    {
        return false;
    }

    QDialog dialog(parent);
    dialog.setWindowTitle(QObject::tr("编辑虚拟信号"));
    dialog.setModal(true);
    dialog.resize(420, 0);

    auto* root = new QVBoxLayout(&dialog);
    auto* formHost = new QWidget(&dialog);
    auto* form = new QFormLayout(formHost);

    auto* nameEdit = new QLineEdit(formHost);
    auto* originLabel = new QLabel(formHost);
    auto* sourceRefLabel = new QLabel(formHost);
    auto* armCombo = new QComboBox(formHost);
    armCombo->addItem(QObject::tr("未分配"), QString());
    for (int index = 0; index < armIds.size(); ++index)
    {
        armCombo->addItem(index < armNames.size() ? armNames.at(index) : armIds.at(index), armIds.at(index));
    }
    auto* syncModeCombo = new QComboBox(formHost);
    syncModeCombo->addItem(QObject::tr("手动"), static_cast<int>(RobotVirtualSignalSyncMode::Manual));
    syncModeCombo->addItem(QObject::tr("自动"), static_cast<int>(RobotVirtualSignalSyncMode::Auto));
    auto* typeCombo = new QComboBox(formHost);
    typeCombo->addItem(QStringLiteral("bool"), QStringLiteral("bool"));
    typeCombo->addItem(QStringLiteral("int"), QStringLiteral("int"));
    auto* accessRow = new QWidget(formHost);
    auto* accessLayout = new QHBoxLayout(accessRow);
    accessLayout->setContentsMargins(0, 0, 0, 0);
    auto* singleRadio = new QRadioButton(QObject::tr("单独"), accessRow);
    auto* batchRadio = new QRadioButton(QObject::tr("批量"), accessRow);
    accessLayout->addWidget(singleRadio);
    accessLayout->addWidget(batchRadio);
    accessLayout->addStretch();
    auto* addressEdit = new QLineEdit(formHost);
    addressEdit->setPlaceholderText(QObject::tr("起始位，如 0"));
    auto* addressEndEdit = new QLineEdit(formHost);
    addressEndEdit->setPlaceholderText(QObject::tr("终止位，如 10"));
    auto* addressEndLabel = fieldLabel(QObject::tr("终止位"), formHost);
    auto* boolValueCheck = new QCheckBox(QObject::tr("True / 1"), formHost);
    auto* intValueSpin = new QSpinBox(formHost);
    intValueSpin->setRange(-32768, 32767);
    auto* valueStackHost = new QWidget(formHost);
    auto* valueStack = new QVBoxLayout(valueStackHost);
    valueStack->setContentsMargins(0, 0, 0, 0);
    valueStack->addWidget(boolValueCheck);
    valueStack->addWidget(intValueSpin);
    auto* valLabel = new QLabel(QStringLiteral("Val-[-]"), formHost);
    valLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    auto* descriptionEdit = new QTextEdit(formHost);
    descriptionEdit->setMaximumHeight(80);
    auto* syncHint = new QLabel(formHost);
    syncHint->setWordWrap(true);
    syncHint->setStyleSheet(QStringLiteral("color: #1565C0;"));
    auto* syncButton = new QPushButton(QObject::tr("同步"), &dialog);

    form->addRow(fieldLabel(QObject::tr("名称"), formHost), nameEdit);
    form->addRow(fieldLabel(QObject::tr("来源"), formHost), originLabel);
    form->addRow(fieldLabel(QObject::tr("所属机械臂"), formHost), armCombo);
    form->addRow(fieldLabel(QObject::tr("程序引用"), formHost), sourceRefLabel);
    form->addRow(fieldLabel(QObject::tr("同步模式"), formHost), syncModeCombo);
    form->addRow(fieldLabel(QObject::tr("数据类型"), formHost), typeCombo);
    form->addRow(fieldLabel(QObject::tr("访问"), formHost), accessRow);
    form->addRow(fieldLabel(QObject::tr("起始位"), formHost), addressEdit);
    form->addRow(addressEndLabel, addressEndEdit);
    form->addRow(fieldLabel(QObject::tr("当前值"), formHost), valueStackHost);
    form->addRow(QString(), valLabel);
    form->addRow(fieldLabel(QObject::tr("说明"), formHost), descriptionEdit);
    root->addWidget(formHost);
    root->addWidget(syncHint);

    auto* ioRow = new QWidget(&dialog);
    auto* ioLayout = new QHBoxLayout(ioRow);
    ioLayout->setContentsMargins(0, 0, 0, 0);
    ioLayout->addWidget(syncButton);
    ioLayout->addStretch();
    root->addWidget(ioRow);

    const bool isManualOrigin = signal.origin == RobotVirtualSignalOrigin::Manual;
    nameEdit->setText(signal.name);
    nameEdit->setReadOnly(!isManualOrigin);
    originLabel->setText(isManualOrigin ? QObject::tr("手动") : QObject::tr("程序"));
    sourceRefLabel->setText(signal.sourceRef);
    sourceRefLabel->setVisible(!isManualOrigin);
    armCombo->setEnabled(isManualOrigin);
    const int armIndex = armCombo->findData(signal.armId);
    armCombo->setCurrentIndex(armIndex >= 0 ? armIndex : 0);
    syncModeCombo->setCurrentIndex(
        signal.syncMode == RobotVirtualSignalSyncMode::Auto ? 1 : 0);
    const int typeIndex = typeCombo->findData(robotCommDataTypeToString(signal.dataType));
    typeCombo->setCurrentIndex(typeIndex >= 0 ? typeIndex : 0);
    addressEdit->setText(signal.address);
    addressEndEdit->setText(signal.addressEnd);
    if (signal.isBatch())
    {
        batchRadio->setChecked(true);
    }
    else
    {
        singleRadio->setChecked(true);
    }

    const auto currentType = [&]() {
        return robotCommDataTypeFromString(typeCombo->currentData().toString());
    };
    const auto currentEditorValue = [&]() -> QVariant {
        return currentType() == RobotCommDataType::Bool
                   ? QVariant(boolValueCheck->isChecked())
                   : QVariant(intValueSpin->value());
    };
    const auto currentQuantity = [&]() {
        return robotCommRangeCount(
            addressEdit->text(),
            batchRadio->isChecked() ? addressEndEdit->text() : QString());
    };
    const auto currentFilledValue = [&]() {
        return robotCommFillValue(currentType(), currentQuantity(), currentEditorValue());
    };
    const auto applyDialogRangeToEngine = [&]() {
        if (!engine)
        {
            return;
        }
        for (RobotVirtualSignal& item : engine->graph().virtualSignals)
        {
            if (item.id != signal.id)
            {
                continue;
            }
            item.address = addressEdit->text().trimmed();
            item.addressEnd = batchRadio->isChecked() ? addressEndEdit->text().trimmed() : QString();
            item.dataType = currentType();
            break;
        }
    };
    const auto restoreOriginalRange = [&]() {
        if (!engine)
        {
            return;
        }
        for (RobotVirtualSignal& item : engine->graph().virtualSignals)
        {
            if (item.id != signal.id)
            {
                continue;
            }
            item.address = signal.address;
            item.addressEnd = signal.addressEnd;
            item.dataType = signal.dataType;
            break;
        }
    };

    const auto refreshAccessUi = [&]() {
        const bool batch = batchRadio->isChecked();
        addressEndLabel->setVisible(batch);
        addressEndEdit->setVisible(batch);
    };

    const auto refreshValueEditors = [&]() {
        const bool isBool = currentType() == RobotCommDataType::Bool;
        boolValueCheck->setVisible(isBool);
        intValueSpin->setVisible(!isBool);
    };

    const auto relatedNames = [&](bool outputs, bool inputs) -> QStringList {
        QStringList names;
        for (const RobotSignalBinding& binding : graph.bindings)
        {
            if (outputs && binding.sourceId == signal.id)
            {
                names.append(graph.objectDisplayName(binding.targetId));
            }
            if (inputs && binding.targetId == signal.id)
            {
                names.append(graph.objectDisplayName(binding.sourceId));
            }
        }
        return names;
    };

    const auto refreshSyncUi = [&]() {
        const QStringList outputs = relatedNames(true, false);
        const QStringList inputs = relatedNames(false, true);
        const bool hasBinding = !outputs.isEmpty() || !inputs.isEmpty();
        const bool manualSync =
            syncModeCombo->currentData().toInt() == static_cast<int>(RobotVirtualSignalSyncMode::Manual);
        syncButton->setVisible(true);
        syncButton->setEnabled(hasBinding && engine != nullptr);

        QStringList parts;
        if (!outputs.isEmpty())
        {
            parts.append(QObject::tr("写出到 %1（虚拟值写入物理点，再写入设备）")
                             .arg(outputs.join(QStringLiteral("、"))));
        }
        if (!inputs.isEmpty())
        {
            parts.append(QObject::tr("从 %1 读入（物理点写入虚拟信号）")
                             .arg(inputs.join(QStringLiteral("、"))));
        }
        if (parts.isEmpty())
        {
            syncHint->setText(
                QObject::tr("尚未绑定物理点。绑定后点击「同步」会按输出→输入方向传值。"));
        }
        else if (manualSync)
        {
            syncHint->setText(QObject::tr("手动模式：点击「同步」按绑定方向传值（%1）。")
                                  .arg(parts.join(QStringLiteral("；"))));
        }
        else
        {
            syncHint->setText(QObject::tr("自动模式：沿箭头实时同步。也可点击「同步」立即执行（%1）。")
                                  .arg(parts.join(QStringLiteral("；"))));
        }
        syncHint->setStyleSheet(QStringLiteral("color: #1565C0;"));
    };

    refreshAccessUi();
    refreshValueEditors();
    refreshSyncUi();
    QObject::connect(singleRadio, &QRadioButton::toggled, &dialog, refreshAccessUi);
    QObject::connect(typeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dialog, refreshValueEditors);
    QObject::connect(syncModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dialog, refreshSyncUi);

    applyScalarToEditors(currentValue, boolValueCheck, intValueSpin);
    setValLabel(valLabel, currentValue);
    descriptionEdit->setPlainText(signal.description);

    QObject::connect(syncButton, &QPushButton::clicked, &dialog, [&]() {
        if (!engine)
        {
            return;
        }
        applyDialogRangeToEngine();
        QString error;
        engine->setVirtualSignalValue(signal.id, currentFilledValue(), false, &error);
        if (!engine->syncVirtualBindings(signal.id, true, &error))
        {
            syncHint->setText(error.isEmpty() ? QObject::tr("同步失败") : error);
            syncHint->setStyleSheet(QStringLiteral("color: #C62828;"));
            return;
        }
        const QVariant synced = engine->cachedObjectValue(signal.id);
        applyScalarToEditors(synced, boolValueCheck, intValueSpin);
        setValLabel(valLabel, synced);
        const QVariant physicalValue = [&]() {
            for (const RobotSignalBinding& binding : engine->graph().bindings)
            {
                if (binding.sourceId == signal.id)
                {
                    return engine->cachedObjectValue(binding.targetId);
                }
            }
            return QVariant();
        }();
        syncHint->setStyleSheet(QStringLiteral("color: #2E7D32;"));
        if (physicalValue.isValid())
        {
            syncHint->setText(QObject::tr("已按绑定方向同步。虚拟 %1，物理 %2")
                                  .arg(valLabel->text(),
                                       QStringLiteral("Val-%1").arg(robotCommFormatValue(physicalValue))));
        }
        else
        {
            syncHint->setText(QObject::tr("已按绑定方向同步。%1").arg(valLabel->text()));
        }
    });

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    root->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    if (dialog.exec() != QDialog::Accepted)
    {
        restoreOriginalRange();
        return false;
    }

    RobotVirtualSignal edited = signal;
    if (isManualOrigin)
    {
        edited.name = nameEdit->text().trimmed();
        edited.armId = armCombo->currentData().toString();
    }
    edited.syncMode = static_cast<RobotVirtualSignalSyncMode>(syncModeCombo->currentData().toInt());
    edited.dataType = currentType();
    edited.address = addressEdit->text().trimmed();
    edited.addressEnd = batchRadio->isChecked() ? addressEndEdit->text().trimmed() : QString();
    edited.description = descriptionEdit->toPlainText().trimmed();
    applyDialogRangeToEngine();

    const QVariant newValue = currentFilledValue();

    result->signal = edited;
    result->value = newValue;
    result->valueChanged = !currentValue.isValid() || currentValue != newValue;
    return true;
}

bool RobotSignalEditDialogs::editSignalBinding(
    RobotSignalBinding* binding,
    const RobotSignalGraph& graph,
    QWidget* parent)
{
    if (!binding)
    {
        return false;
    }

    QDialog dialog(parent);
    dialog.setWindowTitle(QObject::tr("编辑信号绑定"));
    dialog.setModal(true);

    QStringList objectIds;
    QStringList objectNames;
    for (const RobotVirtualSignal& signal : graph.virtualSignals)
    {
        objectIds.append(signal.id);
        objectNames.append(signal.name);
    }
    for (const RobotPhysicalEndpoint& endpoint : graph.endpoints)
    {
        if (!objectIds.contains(endpoint.id))
        {
            objectIds.append(endpoint.id);
            objectNames.append(endpoint.name);
        }
    }

    auto* root = new QVBoxLayout(&dialog);
    auto* formHost = new QWidget(&dialog);
    auto* form = new QFormLayout(formHost);
    auto* sourceCombo = new QComboBox(formHost);
    auto* targetCombo = new QComboBox(formHost);
    auto* invertCheck = new QCheckBox(QObject::tr("取反"), formHost);
    sourceCombo->addItems(objectNames);
    targetCombo->addItems(objectNames);
    sourceCombo->setCurrentIndex(qMax(0, objectIds.indexOf(binding->sourceId)));
    targetCombo->setCurrentIndex(qMax(0, objectIds.indexOf(binding->targetId)));
    invertCheck->setChecked(binding->invert);

    form->addRow(fieldLabel(QObject::tr("输出"), formHost), sourceCombo);
    form->addRow(fieldLabel(QObject::tr("输入"), formHost), targetCombo);
    form->addRow(QString(), invertCheck);
    root->addWidget(formHost);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    root->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    if (dialog.exec() != QDialog::Accepted)
    {
        return false;
    }

    const int sourceIndex = sourceCombo->currentIndex();
    const int targetIndex = targetCombo->currentIndex();
    if (sourceIndex >= 0 && sourceIndex < objectIds.size())
    {
        binding->sourceId = objectIds.at(sourceIndex);
    }
    if (targetIndex >= 0 && targetIndex < objectIds.size())
    {
        binding->targetId = objectIds.at(targetIndex);
    }
    binding->invert = invertCheck->isChecked();
    return true;
}
