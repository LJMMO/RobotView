#include "ui/properties/RobotLogicInstructionPropertyPage.h"

#include "simulation/RobotMotionInstructionType.h"
#include "ui/properties/RobotPropertyFormUtils.h"

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

using namespace RobotPropertyFormUtils;

RobotLogicInstructionPropertyPage::RobotLogicInstructionPropertyPage(QWidget* parent)
    : RobotPropertyPage(parent)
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
    durationSecSpin_ = new QDoubleSpinBox(formHost);
    durationSecSpin_->setRange(0.1, 3600.0);
    durationSecSpin_->setDecimals(2);
    durationSecSpin_->setSingleStep(0.1);
    durationSecSpin_->setSuffix(tr(" s"));
    durationSecSpin_->setKeyboardTracking(false);
    signalEdit_ = new QLineEdit(formHost);
    attachFrameEdit_ = new QLineEdit(formHost);
    attachParentEdit_ = new QLineEdit(formHost);

    durationLabel_ = createFieldLabel(tr("等待时间"), formHost);
    signalLabel_ = createFieldLabel(tr("信号名"), formHost);
    attachFrameLabel_ = createFieldLabel(tr("坐标系"), formHost);
    attachParentLabel_ = createFieldLabel(tr("父坐标系"), formHost);

    form->addRow(createFieldLabel(tr("指令类型"), formHost), typeValue_);
    form->addRow(createFieldLabel(tr("名称"), formHost), nameEdit_);
    form->addRow(durationLabel_, durationSecSpin_);
    form->addRow(signalLabel_, signalEdit_);
    form->addRow(attachFrameLabel_, attachFrameEdit_);
    form->addRow(attachParentLabel_, attachParentEdit_);
    root->addWidget(formHost);
    root->addStretch();

    connect(nameEdit_, &QLineEdit::editingFinished, this, &RobotLogicInstructionPropertyPage::onFieldEdited);
    connect(durationSecSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &RobotLogicInstructionPropertyPage::onFieldEdited);
    connect(signalEdit_, &QLineEdit::editingFinished, this, &RobotLogicInstructionPropertyPage::onFieldEdited);
    connect(attachFrameEdit_, &QLineEdit::editingFinished, this, &RobotLogicInstructionPropertyPage::onFieldEdited);
    connect(attachParentEdit_, &QLineEdit::editingFinished, this, &RobotLogicInstructionPropertyPage::onFieldEdited);
}

void RobotLogicInstructionPropertyPage::load(int index, const RobotMotionInstruction& instruction)
{
    if (!robotInstructionIsLogic(instruction.type))
    {
        clear();
        return;
    }

    loading_ = true;
    instructionIndex_ = index;
    type_ = instruction.type;
    typeValue_->setText(robotMotionInstructionTypeLabel(instruction.type));
    nameEdit_->setText(instruction.name);
    durationSecSpin_->setValue(std::max(0.1, instruction.durationMs / 1000.0));
    signalEdit_->setText(instruction.actionSignal);
    attachFrameEdit_->setText(instruction.attachFrameId);
    attachParentEdit_->setText(instruction.attachParentId);
    updateFieldVisibility(instruction.type);
    loading_ = false;
}

void RobotLogicInstructionPropertyPage::clear()
{
    loading_ = true;
    instructionIndex_ = -1;
    type_ = RobotMotionInstructionType::Wait;
    typeValue_->clear();
    nameEdit_->clear();
    durationSecSpin_->setValue(2.0);
    signalEdit_->clear();
    attachFrameEdit_->clear();
    attachParentEdit_->clear();
    updateFieldVisibility(type_);
    loading_ = false;
}

void RobotLogicInstructionPropertyPage::updateFieldVisibility(RobotMotionInstructionType type)
{
    const bool showDuration = robotInstructionIsLogic(type);
    const bool showSignal =
        type == RobotMotionInstructionType::On || type == RobotMotionInstructionType::Off;
    const bool showAttach = type == RobotMotionInstructionType::AttachFrame;

    durationLabel_->setText(
        type == RobotMotionInstructionType::Wait ? tr("等待时间") : tr("执行时长"));
    durationLabel_->setVisible(showDuration);
    durationSecSpin_->setVisible(showDuration);
    signalLabel_->setVisible(showSignal);
    signalEdit_->setVisible(showSignal);
    attachFrameLabel_->setVisible(showAttach);
    attachFrameEdit_->setVisible(showAttach);
    attachParentLabel_->setVisible(showAttach);
    attachParentEdit_->setVisible(showAttach);
}

RobotMotionInstruction RobotLogicInstructionPropertyPage::collectInstruction() const
{
    RobotMotionInstruction instruction;
    instruction.type = type_;
    instruction.name = nameEdit_ ? nameEdit_->text().trimmed() : QString();
    instruction.durationMs = static_cast<int>(
        std::lround((durationSecSpin_ ? durationSecSpin_->value() : 2.0) * 1000.0));
    instruction.durationMs = std::max(100, instruction.durationMs);
    instruction.actionSignal = signalEdit_ ? signalEdit_->text().trimmed() : QString();
    instruction.attachFrameId = attachFrameEdit_ ? attachFrameEdit_->text().trimmed() : QString();
    instruction.attachParentId = attachParentEdit_ ? attachParentEdit_->text().trimmed() : QString();
    return instruction;
}

void RobotLogicInstructionPropertyPage::onFieldEdited()
{
    if (loading_ || instructionIndex_ < 0)
    {
        return;
    }
    Q_EMIT instructionEdited(instructionIndex_, collectInstruction());
}
