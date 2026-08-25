#ifndef _ROBOTVIEW_FRAME_INSTRUCTION_PROPERTY_PAGE_H_
#define _ROBOTVIEW_FRAME_INSTRUCTION_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "ui/properties/RobotPropertyPage.h"

class QComboBox;
class QLabel;
class QLineEdit;

class ROBOTMODELVIEWER_API RobotFrameInstructionPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotFrameInstructionPropertyPage(QWidget* parent = nullptr);

    QString title() const override;
    void load(
        int index,
        const RobotMotionInstruction& instruction,
        const RobotArmFrameSet& frameSet);
    void clear() override;

signals:
    void instructionEdited(int index, const RobotMotionInstruction& instruction);

private slots:
    void onFieldEdited();

private:
    void setupUi();
    RobotMotionInstruction collectInstruction() const;
    void rebuildFrameCombo(const RobotArmFrameSet& frameSet);

    int instructionIndex_ = -1;
    RobotMotionInstructionType type_ = RobotMotionInstructionType::SetUserFrame;
    bool loading_ = false;

    QLabel* typeValue_ = nullptr;
    QLineEdit* nameEdit_ = nullptr;
    QComboBox* frameCombo_ = nullptr;
};

#endif // _ROBOTVIEW_FRAME_INSTRUCTION_PROPERTY_PAGE_H_
