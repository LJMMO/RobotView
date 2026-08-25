#ifndef _ROBOTVIEW_ARM_FRAME_PROPERTY_PAGE_H_
#define _ROBOTVIEW_ARM_FRAME_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "simulation/RobotArmFrameSet.h"
#include "ui/properties/RobotPropertyPage.h"

class QDoubleSpinBox;
class QLabel;
class QLineEdit;

class ROBOTMODELVIEWER_API RobotArmFramePropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotArmFramePropertyPage(QWidget* parent = nullptr);

    QString title() const override;
    void load(const RobotArmFrameEntry& entry);
    void clear() override;

signals:
    void frameEdited(const RobotArmFrameEntry& entry);

private slots:
    void onFieldEdited();

private:
    void setupUi();
    void updatePoseFieldVisibility();
    RobotArmFrameEntry collectEntry() const;

    RobotArmFrameEntry entry_;
    bool loading_ = false;

    QLabel* kindValue_ = nullptr;
    QLabel* toolHintLabel_ = nullptr;
    QLineEdit* nameEdit_ = nullptr;
    QLineEdit* controllerIndexEdit_ = nullptr;
    QDoubleSpinBox* xSpin_ = nullptr;
    QDoubleSpinBox* ySpin_ = nullptr;
    QDoubleSpinBox* zSpin_ = nullptr;
    QDoubleSpinBox* rxSpin_ = nullptr;
    QDoubleSpinBox* rySpin_ = nullptr;
    QDoubleSpinBox* rzSpin_ = nullptr;
};

#endif // _ROBOTVIEW_ARM_FRAME_PROPERTY_PAGE_H_
