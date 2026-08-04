#ifndef _ROBOTVIEW_LOGIC_INSTRUCTION_PROPERTY_PAGE_H_
#define _ROBOTVIEW_LOGIC_INSTRUCTION_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "simulation/RobotMotionInstruction.h"
#include "ui/properties/RobotPropertyPage.h"

class QDoubleSpinBox;
class QLabel;
class QLineEdit;

/// 逻辑指令属性页（Wait / On / Off / AttachFrame），显示在左侧「属性」停靠框。
class ROBOTMODELVIEWER_API RobotLogicInstructionPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotLogicInstructionPropertyPage(QWidget* parent = nullptr);

    QString title() const override;
    void load(int index, const RobotMotionInstruction& instruction);
    void clear() override;

signals:
    void instructionEdited(int index, const RobotMotionInstruction& instruction);

private slots:
    void onFieldEdited();

private:
    void setupUi();
    void updateFieldVisibility(RobotMotionInstructionType type);
    RobotMotionInstruction collectInstruction() const;

    int instructionIndex_ = -1;
    RobotMotionInstructionType type_ = RobotMotionInstructionType::Wait;
    bool loading_ = false;

    QLabel* typeValue_ = nullptr;
    QLineEdit* nameEdit_ = nullptr;
    QLabel* durationLabel_ = nullptr;
    QDoubleSpinBox* durationSecSpin_ = nullptr;
    QLabel* signalLabel_ = nullptr;
    QLineEdit* signalEdit_ = nullptr;
    QLabel* attachFrameLabel_ = nullptr;
    QLineEdit* attachFrameEdit_ = nullptr;
    QLabel* attachParentLabel_ = nullptr;
    QLineEdit* attachParentEdit_ = nullptr;
};

#endif // _ROBOTVIEW_LOGIC_INSTRUCTION_PROPERTY_PAGE_H_
