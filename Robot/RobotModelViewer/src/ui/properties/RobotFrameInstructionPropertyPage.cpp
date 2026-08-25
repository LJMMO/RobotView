#include "ui/properties/RobotFrameInstructionPropertyPage.h"

#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstructionType.h"
#include "ui/properties/RobotPropertyFormUtils.h"

#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QVBoxLayout>

using namespace RobotPropertyFormUtils;

RobotFrameInstructionPropertyPage::RobotFrameInstructionPropertyPage(QWidget* parent)
    : RobotPropertyPage(parent)
{
    setupUi();
}

QString RobotFrameInstructionPropertyPage::title() const
{
    return tr("%1 属性").arg(robotMotionInstructionTypeLabel(type_));
}

void RobotFrameInstructionPropertyPage::setupUi()
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);

    auto* formHost = new QWidget(this);
    auto* form = new QFormLayout(formHost);
    form->setContentsMargins(0, 0, 0, 0);
    form->setSpacing(10);

    typeValue_ = createValueLabel(formHost);
    nameEdit_ = new QLineEdit(formHost);
    frameCombo_ = new QComboBox(formHost);

    form->addRow(createFieldLabel(tr("指令类型"), formHost), typeValue_);
    form->addRow(createFieldLabel(tr("名称"), formHost), nameEdit_);
    form->addRow(createFieldLabel(tr("坐标系"), formHost), frameCombo_);
    root->addWidget(formHost);
    root->addStretch();

    connect(nameEdit_, &QLineEdit::editingFinished, this, &RobotFrameInstructionPropertyPage::onFieldEdited);
    connect(frameCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
        if (!loading_)
        {
            onFieldEdited();
        }
    });
}

void RobotFrameInstructionPropertyPage::rebuildFrameCombo(const RobotArmFrameSet& frameSet)
{
    const QString previousId = frameCombo_->currentData().toString();
    frameCombo_->clear();
    const RobotArmFrameKind kind = type_ == RobotMotionInstructionType::SetToolFrame
        ? RobotArmFrameKind::Tool
        : RobotArmFrameKind::User;
    for (const RobotArmFrameEntry& entry : frameSet.entriesByKind(kind))
    {
        const QString label = QStringLiteral("%1 (UF%2)")
                                  .arg(entry.name)
                                  .arg(entry.controllerIndex);
        frameCombo_->addItem(
            type_ == RobotMotionInstructionType::SetToolFrame
                ? QStringLiteral("%1 (UT%2)").arg(entry.name).arg(entry.controllerIndex)
                : label,
            entry.id);
    }

    const int index = frameCombo_->findData(previousId);
    if (index >= 0)
    {
        frameCombo_->setCurrentIndex(index);
    }
}

void RobotFrameInstructionPropertyPage::load(
    int index,
    const RobotMotionInstruction& instruction,
    const RobotArmFrameSet& frameSet)
{
    loading_ = true;
    instructionIndex_ = index;
    type_ = instruction.type;
    typeValue_->setText(robotMotionInstructionTypeLabel(type_));
    nameEdit_->setText(instruction.name);
    rebuildFrameCombo(frameSet);
    const int comboIndex = frameCombo_->findData(instruction.frameEntryId);
    if (comboIndex >= 0)
    {
        frameCombo_->setCurrentIndex(comboIndex);
    }
    loading_ = false;
}

void RobotFrameInstructionPropertyPage::clear()
{
    loading_ = true;
    instructionIndex_ = -1;
    typeValue_->clear();
    nameEdit_->clear();
    frameCombo_->clear();
    loading_ = false;
}

RobotMotionInstruction RobotFrameInstructionPropertyPage::collectInstruction() const
{
    RobotMotionInstruction instruction;
    instruction.type = type_;
    instruction.name = nameEdit_->text().trimmed();
    instruction.frameEntryId = frameCombo_->currentData().toString();
    instruction.durationMs = 200;
    return instruction;
}

void RobotFrameInstructionPropertyPage::onFieldEdited()
{
    if (loading_ || instructionIndex_ < 0)
    {
        return;
    }
    emit instructionEdited(instructionIndex_, collectInstruction());
}
