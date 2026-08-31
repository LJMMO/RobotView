#include "ui/properties/RobotVirtualSignalPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"
#include "ui/properties/RobotPropertyFormUtils.h"
#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QTextEdit>
#include <QVBoxLayout>
#include <QWidget>

using namespace RobotPropertyFormUtils;

ROBOT_REGISTER_PROPERTY_PAGE("virtualSignal", RobotVirtualSignalPropertyPage)

RobotVirtualSignalPropertyPage::RobotVirtualSignalPropertyPage(QWidget* parent)
    : RobotPropertyPage(RobotPropertyPageIds::VirtualSignal, tr("虚拟信号"), parent)
{
    setupUi();
}

void RobotVirtualSignalPropertyPage::setupUi()
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    auto* formHost = new QWidget(this);
    auto* form = new QFormLayout(formHost);

    nameEdit_ = new QLineEdit(formHost);
    originEdit_ = new QLineEdit(formHost);
    originEdit_->setReadOnly(true);
    sourceRefEdit_ = new QLineEdit(formHost);
    sourceRefEdit_->setReadOnly(true);
    armCombo_ = new QComboBox(formHost);
    typeCombo_ = new QComboBox(formHost);
    typeCombo_->addItem(QStringLiteral("bool"), QStringLiteral("bool"));
    typeCombo_->addItem(QStringLiteral("int"), QStringLiteral("int"));
    addressEdit_ = new QLineEdit(formHost);
    addressEdit_->setPlaceholderText(tr("起始位；空终止位表示单独访问"));
    addressEndEdit_ = new QLineEdit(formHost);
    addressEndEdit_->setPlaceholderText(tr("终止位，留空为单独"));
    descriptionEdit_ = new QTextEdit(formHost);
    descriptionEdit_->setMaximumHeight(80);

    form->addRow(createFieldLabel(tr("名称"), formHost), nameEdit_);
    form->addRow(createFieldLabel(tr("来源"), formHost), originEdit_);
    form->addRow(createFieldLabel(tr("所属机械臂"), formHost), armCombo_);
    form->addRow(createFieldLabel(tr("程序引用"), formHost), sourceRefEdit_);
    form->addRow(createFieldLabel(tr("数据类型"), formHost), typeCombo_);
    form->addRow(createFieldLabel(tr("起始位"), formHost), addressEdit_);
    form->addRow(createFieldLabel(tr("终止位"), formHost), addressEndEdit_);
    form->addRow(createFieldLabel(tr("说明"), formHost), descriptionEdit_);
    root->addWidget(formHost);
    root->addStretch();

    connect(nameEdit_, &QLineEdit::editingFinished, this, &RobotVirtualSignalPropertyPage::onFieldEdited);
    connect(armCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotVirtualSignalPropertyPage::onFieldEdited);
    connect(typeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotVirtualSignalPropertyPage::onFieldEdited);
    connect(addressEdit_, &QLineEdit::editingFinished, this, &RobotVirtualSignalPropertyPage::onFieldEdited);
    connect(addressEndEdit_, &QLineEdit::editingFinished, this, &RobotVirtualSignalPropertyPage::onFieldEdited);
    connect(descriptionEdit_, &QTextEdit::textChanged, this, &RobotVirtualSignalPropertyPage::onFieldEdited);
}

void RobotVirtualSignalPropertyPage::refreshArmCombo()
{
    armCombo_->clear();
    armCombo_->addItem(tr("未分配"), QString());
    for (int index = 0; index < armIds_.size(); ++index)
    {
        armCombo_->addItem(armNames_.value(index), armIds_.value(index));
    }
    const int armIndex = armCombo_->findData(signal_.armId);
    armCombo_->setCurrentIndex(armIndex >= 0 ? armIndex : 0);
}

bool RobotVirtualSignalPropertyPage::load(const RobotPropertyPayload& payload)
{
    RobotVirtualSignalData data;
    if (!payload.tryGet(data))
    {
        return false;
    }

    loading_ = true;
    signal_ = data.signal;
    armIds_ = data.armIds;
    armNames_ = data.armNames;
    nameEdit_->setText(signal_.name);
    originEdit_->setText(signal_.origin == RobotVirtualSignalOrigin::Manual ? tr("手动") : tr("程序"));
    sourceRefEdit_->setText(signal_.sourceRef);
    sourceRefEdit_->setVisible(signal_.origin == RobotVirtualSignalOrigin::Program);
    sourceRefEdit_->parentWidget()->setVisible(signal_.origin == RobotVirtualSignalOrigin::Program);
    refreshArmCombo();
    armCombo_->setEnabled(signal_.origin == RobotVirtualSignalOrigin::Manual);
    const int typeIndex = typeCombo_->findData(robotCommDataTypeToString(signal_.dataType));
    typeCombo_->setCurrentIndex(typeIndex >= 0 ? typeIndex : 0);
    typeCombo_->setEnabled(signal_.origin == RobotVirtualSignalOrigin::Manual);
    addressEdit_->setText(signal_.address);
    addressEndEdit_->setText(signal_.addressEnd);
    descriptionEdit_->setPlainText(signal_.description);
    loading_ = false;
    return true;
}

void RobotVirtualSignalPropertyPage::clear()
{
    loading_ = true;
    signal_ = {};
    armIds_.clear();
    armNames_.clear();
    nameEdit_->clear();
    originEdit_->clear();
    sourceRefEdit_->clear();
    armCombo_->clear();
    addressEdit_->clear();
    addressEndEdit_->clear();
    descriptionEdit_->clear();
    loading_ = false;
}

void RobotVirtualSignalPropertyPage::onFieldEdited()
{
    if (loading_)
    {
        return;
    }

    signal_.name = nameEdit_->text().trimmed();
    if (signal_.origin == RobotVirtualSignalOrigin::Manual)
    {
        signal_.armId = armCombo_->currentData().toString();
        signal_.dataType = robotCommDataTypeFromString(typeCombo_->currentData().toString());
    }
    signal_.address = addressEdit_->text().trimmed();
    signal_.addressEnd = addressEndEdit_->text().trimmed();
    signal_.description = descriptionEdit_->toPlainText().trimmed();

    RobotVirtualSignalData data;
    data.signal = signal_;
    data.armIds = armIds_;
    data.armNames = armNames_;
    emit committed(RobotPropertyPayload::make(RobotPropertyPageIds::VirtualSignal, data));
}
