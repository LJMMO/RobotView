#ifndef _ROBOTVIEW_CALL_INSTRUCTION_PROPERTY_PAGE_H_
#define _ROBOTVIEW_CALL_INSTRUCTION_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "simulation/RobotMotionInstruction.h"
#include "ui/properties/RobotPropertyPage.h"

class QComboBox;
class QLabel;
class QLineEdit;

class ROBOTMODELVIEWER_API RobotCallInstructionPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotCallInstructionPropertyPage(QWidget* parent = nullptr);

    bool load(const RobotPropertyPayload& payload) override;
    void clear() override;

private slots:
    void onFieldEdited();

private:
    void setupUi();
    RobotMotionInstruction collectInstruction() const;

    int instructionIndex_ = -1;
    bool loading_ = false;
    QStringList programIds_;

    QLabel* typeValue_ = nullptr;
    QLineEdit* nameEdit_ = nullptr;
    QComboBox* programCombo_ = nullptr;
};

#endif
