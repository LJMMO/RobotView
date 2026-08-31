#include "ui/properties/RobotPhysicalEndpointPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"
#include "ui/properties/RobotPropertyFormUtils.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"
#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QVBoxLayout>

using namespace RobotPropertyFormUtils;

ROBOT_REGISTER_PROPERTY_PAGE("physicalEndpoint", RobotPhysicalEndpointPropertyPage)

RobotPhysicalEndpointPropertyPage::RobotPhysicalEndpointPropertyPage(QWidget* parent)
    : RobotPropertyPage(RobotPropertyPageIds::PhysicalEndpoint, tr("物理点"), parent)
{
    setupUi();
}
void RobotPhysicalEndpointPropertyPage::setupUi()
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    auto* formHost = new QWidget(this);
    auto* form = new QFormLayout(formHost);

    nameEdit_ = new QLineEdit(formHost);
    sessionCombo_ = new QComboBox(formHost);
    addressEdit_ = new QLineEdit(formHost);
    addressEndEdit_ = new QLineEdit(formHost);
    typeCombo_ = new QComboBox(formHost);
    typeCombo_->addItem(QStringLiteral("bool"), QStringLiteral("bool"));
    typeCombo_->addItem(QStringLiteral("int"), QStringLiteral("int"));
    modbusAreaCombo_ = new QComboBox(formHost);
    modbusAreaCombo_->addItem(tr("自动"), QStringLiteral("auto"));
    modbusAreaCombo_->addItem(tr("线圈"), QStringLiteral("coil"));
    modbusAreaCombo_->addItem(tr("保持寄存器"), QStringLiteral("holdingRegister"));
    modbusAreaCombo_->addItem(tr("输入寄存器"), QStringLiteral("inputRegister"));
    modbusAreaCombo_->addItem(tr("离散输入"), QStringLiteral("discreteInput"));
    addressEdit_->setPlaceholderText(tr("起始地址，如 100；空终止位表示单独访问"));
    addressEndEdit_->setPlaceholderText(tr("终止地址，如 110；留空为单独"));
    pollSpin_ = new QSpinBox(formHost);
    pollSpin_->setRange(20, 60000);
    pollSpin_->setSuffix(tr(" ms"));

    form->addRow(createFieldLabel(tr("名称"), formHost), nameEdit_);
    form->addRow(createFieldLabel(tr("会话"), formHost), sessionCombo_);
    form->addRow(createFieldLabel(tr("起始位"), formHost), addressEdit_);
    form->addRow(createFieldLabel(tr("终止位"), formHost), addressEndEdit_);
    form->addRow(createFieldLabel(tr("类型"), formHost), typeCombo_);
    form->addRow(createFieldLabel(tr("Modbus区"), formHost), modbusAreaCombo_);
    form->addRow(createFieldLabel(tr("轮询"), formHost), pollSpin_);
    root->addWidget(formHost);
    root->addStretch();

    connect(nameEdit_, &QLineEdit::editingFinished, this, &RobotPhysicalEndpointPropertyPage::onFieldEdited);
    connect(sessionCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotPhysicalEndpointPropertyPage::onFieldEdited);
    connect(addressEdit_, &QLineEdit::editingFinished, this, &RobotPhysicalEndpointPropertyPage::onFieldEdited);
    connect(addressEndEdit_, &QLineEdit::editingFinished, this, &RobotPhysicalEndpointPropertyPage::onFieldEdited);
    connect(typeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotPhysicalEndpointPropertyPage::onFieldEdited);
    connect(modbusAreaCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotPhysicalEndpointPropertyPage::onFieldEdited);
    connect(pollSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, &RobotPhysicalEndpointPropertyPage::onFieldEdited);
}

bool RobotPhysicalEndpointPropertyPage::load(const RobotPropertyPayload& payload)
{
    RobotPhysicalEndpointData data;
    if (!payload.tryGet(data))
    {
        return false;
    }

    loading_ = true;
    endpoint_ = data.endpoint;
    sessionIds_ = data.sessionIds;
    sessionCombo_->clear();
    sessionCombo_->addItems(data.sessionNames);
    const int sessionIndex = sessionIds_.indexOf(endpoint_.sessionId);
    sessionCombo_->setCurrentIndex(sessionIndex >= 0 ? sessionIndex : 0);
    nameEdit_->setText(endpoint_.name);
    addressEdit_->setText(endpoint_.address);
    addressEndEdit_->setText(endpoint_.addressEnd);
    const int typeIndex = typeCombo_->findData(robotCommDataTypeToString(endpoint_.dataType));
    typeCombo_->setCurrentIndex(typeIndex >= 0 ? typeIndex : 1);
    const int areaIndex = modbusAreaCombo_->findData(robotCommModbusAreaToString(endpoint_.modbusArea));
    modbusAreaCombo_->setCurrentIndex(areaIndex >= 0 ? areaIndex : 0);
    pollSpin_->setValue(endpoint_.pollMs);
    loading_ = false;
    return true;
}
void RobotPhysicalEndpointPropertyPage::clear()
{
    loading_ = true;
    endpoint_ = {};
    sessionIds_.clear();
    sessionCombo_->clear();
    nameEdit_->clear();
    addressEdit_->clear();
    addressEndEdit_->clear();
    loading_ = false;
}

void RobotPhysicalEndpointPropertyPage::onFieldEdited()
{
    if (loading_)
    {
        return;
    }

    endpoint_.name = nameEdit_->text().trimmed();
    const int sessionIndex = sessionCombo_->currentIndex();
    if (sessionIndex >= 0 && sessionIndex < sessionIds_.size())
    {
        endpoint_.sessionId = sessionIds_.at(sessionIndex);
    }
    endpoint_.address = addressEdit_->text().trimmed();
    endpoint_.addressEnd = addressEndEdit_->text().trimmed();
    endpoint_.dataType = robotCommDataTypeFromString(typeCombo_->currentData().toString());
    endpoint_.modbusArea = robotCommModbusAreaFromString(modbusAreaCombo_->currentData().toString());
    endpoint_.pollMs = pollSpin_->value();
    if (endpoint_.pushKey.isEmpty())
    {
        endpoint_.pushKey = endpoint_.id;
    }
    emit committed(RobotPropertyPayload::make(RobotPropertyPageIds::PhysicalEndpoint, endpoint_));
}