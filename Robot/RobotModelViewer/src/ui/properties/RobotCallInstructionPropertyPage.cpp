#include "ui/properties/RobotCallInstructionPropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"
#include "simulation/RobotMotionInstructionType.h"
#include "ui/properties/RobotPropertyFormUtils.h"
#include "ui/properties/RobotPropertyPayloadTypes.h"

#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QVBoxLayout>

using namespace RobotPropertyFormUtils;

ROBOT_REGISTER_PROPERTY_PAGE("callInstruction", RobotCallInstructionPropertyPage)

RobotCallInstructionPropertyPage::RobotCallInstructionPropertyPage(QWidget* parent)
    : RobotPropertyPage(RobotPropertyPageIds::CallInstruction, tr("CALL 属性"), parent)
{
    setupUi();
}

void RobotCallInstructionPropertyPage::setupUi()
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
    programCombo_ = new QComboBox(formHost);

    form->addRow(createFieldLabel(tr("指令类型"), formHost), typeValue_);
    form->addRow(createFieldLabel(tr("名称"), formHost), nameEdit_);
    form->addRow(createFieldLabel(tr("调用程序"), formHost), programCombo_);
    root->addWidget(formHost);
    root->addStretch();

    connect(nameEdit_, &QLineEdit::editingFinished, this, &RobotCallInstructionPropertyPage::onFieldEdited);
    connect(
        programCombo_,
        QOverload<int>::of(&QComboBox::currentIndexChanged),
        this,
        &RobotCallInstructionPropertyPage::onFieldEdited);
}

bool RobotCallInstructionPropertyPage::load(const RobotPropertyPayload& payload)
{
    RobotCallInstructionData data;
    if (!payload.tryGet(data))
    {
        return false;
    }
    if (data.instruction.type != RobotMotionInstructionType::Call)
    {
        return false;
    }

    loading_ = true;
    instructionIndex_ = data.index;
    programIds_ = data.programIds;
    typeValue_->setText(robotMotionInstructionTypeLabel(data.instruction.type));
    nameEdit_->setText(data.instruction.name);

    programCombo_->clear();
    for (int comboIndex = 0; comboIndex < data.programNames.size(); ++comboIndex)
    {
        programCombo_->addItem(data.programNames.value(comboIndex), data.programIds.value(comboIndex));
    }

    const int selectedIndex = programIds_.indexOf(data.instruction.calledProgramId);
    programCombo_->setCurrentIndex(selectedIndex >= 0 ? selectedIndex : 0);
    loading_ = false;
    return true;
}

void RobotCallInstructionPropertyPage::clear()
{
    loading_ = true;
    instructionIndex_ = -1;
    programIds_.clear();
    typeValue_->clear();
    nameEdit_->clear();
    programCombo_->clear();
    loading_ = false;
}

RobotMotionInstruction RobotCallInstructionPropertyPage::collectInstruction() const
{
    RobotMotionInstruction instruction;
    instruction.type = RobotMotionInstructionType::Call;
    instruction.name = nameEdit_ ? nameEdit_->text().trimmed() : QString();
    instruction.durationMs = 0;
    if (programCombo_ && programCombo_->currentIndex() >= 0)
    {
        instruction.calledProgramId = programCombo_->currentData().toString();
    }
    return instruction;
}

void RobotCallInstructionPropertyPage::onFieldEdited()
{
    if (loading_ || instructionIndex_ < 0)
    {
        return;
    }
    RobotCallInstructionData data;
    data.index = instructionIndex_;
    data.instruction = collectInstruction();
    emit committed(RobotPropertyPayload::make(RobotPropertyPageIds::CallInstruction, data));
}
