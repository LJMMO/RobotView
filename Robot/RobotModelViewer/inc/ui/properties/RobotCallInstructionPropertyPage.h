#ifndef _ROBOTVIEW_CALL_INSTRUCTION_PROPERTY_PAGE_H_
#define _ROBOTVIEW_CALL_INSTRUCTION_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "simulation/RobotMotionInstruction.h"
#include "ui/properties/RobotPropertyPage.h"

class QComboBox;
class QLabel;
class QLineEdit;

/// CALL 指令属性页：选择要调用的程序名称。
class ROBOTMODELVIEWER_API RobotCallInstructionPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotCallInstructionPropertyPage(QWidget* parent = nullptr);

    QString title() const override;
    void load(
        int index,
        const RobotMotionInstruction& instruction,
        const QStringList& programIds,
        const QStringList& programNames);
    void clear() override;

signals:
    void instructionEdited(int index, const RobotMotionInstruction& instruction);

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

#endif // _ROBOTVIEW_CALL_INSTRUCTION_PROPERTY_PAGE_H_
