#include "ui/properties/RobotLogicInstructionPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"
#include "ui/properties/RobotPropertyFormUtils.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

using namespace RobotPropertyFormUtils;

ROBOT_REGISTER_PROPERTY_PAGE("logicInstruction", RobotLogicInstructionPropertyPage)

RobotLogicInstructionPropertyPage::RobotLogicInstructionPropertyPage(QWidget* parent)
    : RobotPropertyPage(RobotPropertyPageIds::LogicInstruction, tr("逻辑指令"), parent)
{
    setupUi();
}

QString RobotLogicInstructionPropertyPage::title() const
{
    return tr("%1 属性").arg(robotMotionInstructionTypeLabel(type_));
}

void RobotLogicInstructionPropertyPage::setupUi()
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    auto* formHost = new QWidget(this);
    auto* form = new QFormLayout(formHost);
    form->setContentsMargins(0, 0, 0, 0);
    form->setSpacing(10);
    form->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);

    typeValue_ = createValueLabel(formHost);
    nameEdit_ = new QLineEdit(formHost);
    waitModeCombo_ = new QComboBox(formHost);
    waitModeCombo_->addItem(tr("等待时间"), static_cast<int>(RobotWaitMode::Time));
    waitModeCombo_->addItem(tr("IO 信号"), static_cast<int>(RobotWaitMode::IoSignal));
    waitModeCombo_->addItem(tr("寄存器等于"), static_cast<int>(RobotWaitMode::RegisterEqual));
    durationSecSpin_ = new QDoubleSpinBox(formHost);
    durationSecSpin_->setRange(0.0, 3600.0);
    durationSecSpin_->setDecimals(2);
    durationSecSpin_->setSingleStep(0.1);
    durationSecSpin_->setSpecialValueText(tr("不超时"));
    durationSecSpin_->setSuffix(tr(" s"));
    durationSecSpin_->setKeyboardTracking(false);
    signalEdit_ = new QLineEdit(formHost);
    expectedCombo_ = new QComboBox(formHost);
    expectedCombo_->addItem(tr("开 (1)"), 1);
    expectedCombo_->addItem(tr("关 (0)"), 0);
    valueSpin_ = new QSpinBox(formHost);
    valueSpin_->setRange(-32768, 32767);

    waitModeLabel_ = createFieldLabel(tr("等待条件"), formHost);
    durationLabel_ = createFieldLabel(tr("等待时间"), formHost);
    signalLabel_ = createFieldLabel(tr("信号名"), formHost);
    expectedLabel_ = createFieldLabel(tr("期望"), formHost);
    valueLabel_ = createFieldLabel(tr("数值"), formHost);

    form->addRow(createFieldLabel(tr("指令类型"), formHost), typeValue_);
    form->addRow(createFieldLabel(tr("名称"), formHost), nameEdit_);
    form->addRow(waitModeLabel_, waitModeCombo_);
    form->addRow(durationLabel_, durationSecSpin_);
    form->addRow(signalLabel_, signalEdit_);
    form->addRow(expectedLabel_, expectedCombo_);
    form->addRow(valueLabel_, valueSpin_);
    root->addWidget(formHost);
    root->addStretch();

    connect(nameEdit_, &QLineEdit::editingFinished, this, &RobotLogicInstructionPropertyPage::onFieldEdited);
    connect(waitModeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
        updateFieldVisibility();
        onFieldEdited();
    });
    connect(durationSecSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &RobotLogicInstructionPropertyPage::onFieldEdited);
    connect(signalEdit_, &QLineEdit::editingFinished, this, &RobotLogicInstructionPropertyPage::onFieldEdited);
    connect(expectedCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotLogicInstructionPropertyPage::onFieldEdited);
    connect(valueSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, &RobotLogicInstructionPropertyPage::onFieldEdited);
}

bool RobotLogicInstructionPropertyPage::load(const RobotPropertyPayload& payload)
{
    RobotLogicInstructionData data;
    if (!payload.tryGet(data))
    {
        return false;
    }
    if (!robotInstructionIsLogic(data.instruction.type) ||
        data.instruction.type == RobotMotionInstructionType::SetUserFrame ||
        data.instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        return false;
    }

    loading_ = true;
    instructionIndex_ = data.index;
    type_ = data.instruction.type;
    typeValue_->setText(robotMotionInstructionTypeLabel(data.instruction.type));
    nameEdit_->setText(data.instruction.name);
    const int waitIndex = waitModeCombo_->findData(static_cast<int>(data.instruction.waitMode));
    waitModeCombo_->setCurrentIndex(waitIndex >= 0 ? waitIndex : 0);
    durationSecSpin_->setValue(std::max(0.0, data.instruction.durationMs / 1000.0));
    signalEdit_->setText(data.instruction.actionSignal);
    const int expectedIndex = expectedCombo_->findData(data.instruction.actionValue != 0 ? 1 : 0);
    expectedCombo_->setCurrentIndex(expectedIndex >= 0 ? expectedIndex : 0);
    valueSpin_->setValue(data.instruction.actionValue);
    updateFieldVisibility();
    setTitle(tr("%1 属性").arg(robotMotionInstructionTypeLabel(type_)));
    loading_ = false;
    return true;
}

void RobotLogicInstructionPropertyPage::clear()
{
    loading_ = true;
    instructionIndex_ = -1;
    type_ = RobotMotionInstructionType::Wait;
    typeValue_->clear();
    nameEdit_->clear();
    waitModeCombo_->setCurrentIndex(0);
    durationSecSpin_->setValue(2.0);
    signalEdit_->clear();
    expectedCombo_->setCurrentIndex(0);
    valueSpin_->setValue(0);
    updateFieldVisibility();
    loading_ = false;
}

void RobotLogicInstructionPropertyPage::updateFieldVisibility()
{
    const bool isWait = type_ == RobotMotionInstructionType::Wait;
    const bool isSet = type_ == RobotMotionInstructionType::Set;
    const bool isOnOff =
        type_ == RobotMotionInstructionType::On || type_ == RobotMotionInstructionType::Off;
    const RobotWaitMode waitMode =
        static_cast<RobotWaitMode>(waitModeCombo_->currentData().toInt());
    const bool waitIo = isWait && waitMode == RobotWaitMode::IoSignal;
    const bool waitRegister = isWait && waitMode == RobotWaitMode::RegisterEqual;

    waitModeLabel_->setVisible(isWait);
    waitModeCombo_->setVisible(isWait);
    durationLabel_->setText(isWait ? tr("超时") : tr("执行时长"));
    durationLabel_->setVisible(true);
    durationSecSpin_->setVisible(true);
    signalLabel_->setVisible(isOnOff || isSet || waitIo || waitRegister);
    signalEdit_->setVisible(isOnOff || isSet || waitIo || waitRegister);
    expectedLabel_->setVisible(waitIo);
    expectedCombo_->setVisible(waitIo);
    valueLabel_->setVisible(isSet || waitRegister);
    valueSpin_->setVisible(isSet || waitRegister);
}

RobotMotionInstruction RobotLogicInstructionPropertyPage::collectInstruction() const
{
    RobotMotionInstruction instruction;
    instruction.type = type_;
    instruction.name = nameEdit_ ? nameEdit_->text().trimmed() : QString();
    instruction.waitMode =
        static_cast<RobotWaitMode>(waitModeCombo_ ? waitModeCombo_->currentData().toInt() : 0);
    instruction.durationMs = static_cast<int>(
        std::lround((durationSecSpin_ ? durationSecSpin_->value() : 2.0) * 1000.0));
    if (type_ != RobotMotionInstructionType::Wait || instruction.waitMode == RobotWaitMode::Time)
    {
        instruction.durationMs = std::max(100, instruction.durationMs);
    }
    instruction.actionSignal = signalEdit_ ? signalEdit_->text().trimmed() : QString();
    if (type_ == RobotMotionInstructionType::Set ||
        (type_ == RobotMotionInstructionType::Wait &&
         instruction.waitMode == RobotWaitMode::RegisterEqual))
    {
        instruction.actionValue = valueSpin_ ? valueSpin_->value() : 0;
    }
    else if (type_ == RobotMotionInstructionType::Wait &&
             instruction.waitMode == RobotWaitMode::IoSignal)
    {
        instruction.actionValue = expectedCombo_ ? expectedCombo_->currentData().toInt() : 1;
    }
    return instruction;
}

void RobotLogicInstructionPropertyPage::onFieldEdited()
{
    if (loading_ || instructionIndex_ < 0)
    {
        return;
    }
    RobotLogicInstructionData data;
    data.index = instructionIndex_;
    data.instruction = collectInstruction();
    emit committed(RobotPropertyPayload::make(RobotPropertyPageIds::LogicInstruction, data));
}
