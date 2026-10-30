#ifndef _ROBOTVIEW_LOGIC_INSTRUCTION_PROPERTY_PAGE_H_
#define _ROBOTVIEW_LOGIC_INSTRUCTION_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "simulation/RobotMotionInstruction.h"
#include "ui/properties/RobotPropertyPage.h"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QSpinBox;

class ROBOTMODELVIEWER_API RobotLogicInstructionPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotLogicInstructionPropertyPage(QWidget* parent = nullptr);

    QString title() const override;
    bool load(const RobotPropertyPayload& payload) override;
    void clear() override;

private slots:
    void onFieldEdited();

private:
    void setupUi();
    void updateFieldVisibility();
    RobotMotionInstruction collectInstruction() const;

    int instructionIndex_ = -1;
    RobotMotionInstructionType type_ = RobotMotionInstructionType::Wait;
    bool loading_ = false;

    QLabel* typeValue_ = nullptr;
    QLineEdit* nameEdit_ = nullptr;
    QLabel* waitModeLabel_ = nullptr;
    QComboBox* waitModeCombo_ = nullptr;
    QLabel* durationLabel_ = nullptr;
    QDoubleSpinBox* durationSecSpin_ = nullptr;
    QLabel* signalLabel_ = nullptr;
    QLineEdit* signalEdit_ = nullptr;
    QLabel* expectedLabel_ = nullptr;
    QComboBox* expectedCombo_ = nullptr;
    QLabel* valueLabel_ = nullptr;
    QSpinBox* valueSpin_ = nullptr;
};

#endif
