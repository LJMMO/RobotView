#include "ui/properties/RobotCommSessionPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"
#include "ui/properties/RobotPropertyFormUtils.h"
#include <QComboBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QVBoxLayout>

using namespace RobotPropertyFormUtils;

ROBOT_REGISTER_PROPERTY_PAGE("commSession", RobotCommSessionPropertyPage)

RobotCommSessionPropertyPage::RobotCommSessionPropertyPage(QWidget* parent)
    : RobotPropertyPage(RobotPropertyPageIds::CommSession, tr("通讯会话"), parent)
{
    setupUi();
}
void RobotCommSessionPropertyPage::setupUi()
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    auto* formHost = new QWidget(this);
    auto* form = new QFormLayout(formHost);
    form->setContentsMargins(0, 0, 0, 0);
    form->setSpacing(10);

    nameEdit_ = new QLineEdit(formHost);
    driverCombo_ = new QComboBox(formHost);
    driverCombo_->addItem(QStringLiteral("Modbus TCP"), QStringLiteral("ModbusTcp"));
    driverCombo_->addItem(QStringLiteral("Siemens S7"), QStringLiteral("SiemensS7"));
    roleCombo_ = new QComboBox(formHost);
    roleCombo_->addItem(tr("客户端"), static_cast<int>(RobotCommRole::Client));
    roleCombo_->addItem(tr("服务端"), static_cast<int>(RobotCommRole::Server));
    hostEdit_ = new QLineEdit(formHost);
    portSpin_ = new QSpinBox(formHost);
    portSpin_->setRange(1, 65535);
    unitSpin_ = new QSpinBox(formHost);
    unitSpin_->setRange(0, 255);
    plcCombo_ = new QComboBox(formHost);
    plcCombo_->addItems({QStringLiteral("S1200"), QStringLiteral("S1500"), QStringLiteral("S300"), QStringLiteral("S400"), QStringLiteral("S200")});

    form->addRow(createFieldLabel(tr("名称"), formHost), nameEdit_);
    form->addRow(createFieldLabel(tr("驱动"), formHost), driverCombo_);
    roleLabel_ = createFieldLabel(tr("角色"), formHost);
    form->addRow(roleLabel_, roleCombo_);
    hostLabel_ = createFieldLabel(tr("主机"), formHost);
    hostRow_ = new QWidget(formHost);
    auto* hostLayout = new QHBoxLayout(hostRow_);
    hostLayout->setContentsMargins(0, 0, 0, 0);
    hostLayout->addWidget(hostEdit_);
    form->addRow(hostLabel_, hostRow_);
    portLabel_ = createFieldLabel(tr("端口"), formHost);
    form->addRow(portLabel_, portSpin_);
    form->addRow(createFieldLabel(tr("站号"), formHost), unitSpin_);
    plcLabel_ = createFieldLabel(tr("PLC 类型"), formHost);
    form->addRow(plcLabel_, plcCombo_);
    root->addWidget(formHost);
    root->addStretch();

    connect(nameEdit_, &QLineEdit::editingFinished, this, &RobotCommSessionPropertyPage::onFieldEdited);
    connect(driverCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
        updateFieldVisibility();
        onFieldEdited();
    });
    connect(roleCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
        updateFieldVisibility();
        onFieldEdited();
    });
    connect(hostEdit_, &QLineEdit::editingFinished, this, &RobotCommSessionPropertyPage::onFieldEdited);
    connect(portSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, &RobotCommSessionPropertyPage::onFieldEdited);
    connect(unitSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, &RobotCommSessionPropertyPage::onFieldEdited);
    connect(plcCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotCommSessionPropertyPage::onFieldEdited);
}

bool RobotCommSessionPropertyPage::load(const RobotPropertyPayload& payload)
{
    RobotCommSession session;
    if (!payload.tryGet(session))
    {
        return false;
    }

    loading_ = true;
    session_ = session;
    nameEdit_->setText(session.name);
    const int driverIndex = driverCombo_->findData(session.driver);
    driverCombo_->setCurrentIndex(driverIndex >= 0 ? driverIndex : 0);
    roleCombo_->setCurrentIndex(session.role == RobotCommRole::Server ? 1 : 0);
    hostEdit_->setText(session.host);
    portSpin_->setValue(session.port);
    unitSpin_->setValue(session.unitId);
    const int plcIndex = plcCombo_->findText(session.plcType);
    plcCombo_->setCurrentIndex(plcIndex >= 0 ? plcIndex : 0);
    updateFieldVisibility();
    loading_ = false;
    return true;
}

void RobotCommSessionPropertyPage::clear()
{
    loading_ = true;
    session_ = {};
    nameEdit_->clear();
    hostEdit_->clear();
    loading_ = false;
}

void RobotCommSessionPropertyPage::updateFieldVisibility()
{
    const QString driver = driverCombo_->currentData().toString();
    const bool isModbus = driver == QStringLiteral("ModbusTcp");
    const bool isServer = roleCombo_->currentData().toInt() == static_cast<int>(RobotCommRole::Server);

    roleLabel_->setVisible(isModbus);
    roleCombo_->setVisible(isModbus);
    plcLabel_->setVisible(!isModbus);
    plcCombo_->setVisible(!isModbus);

    hostLabel_->setVisible(isModbus ? !isServer : true);
    hostRow_->setVisible(isModbus ? !isServer : true);
    if (portLabel_)
    {
        portLabel_->setText(isModbus && isServer ? tr("监听端口") : tr("端口"));
    }
    if (isModbus && isServer && hostEdit_->text().isEmpty())
    {
        hostEdit_->setText(QStringLiteral("0.0.0.0"));
    }
}

void RobotCommSessionPropertyPage::onFieldEdited()
{
    if (loading_)
    {
        return;
    }

    session_.name = nameEdit_->text().trimmed();
    session_.driver = driverCombo_->currentData().toString();
    session_.role = static_cast<RobotCommRole>(roleCombo_->currentData().toInt());
    session_.host = hostEdit_->text().trimmed();
    session_.port = portSpin_->value();
    session_.unitId = unitSpin_->value();
    session_.plcType = plcCombo_->currentText();
    emit committed(RobotPropertyPayload::make(RobotPropertyPageIds::CommSession, session_));
}