#ifndef _ROBOTVIEW_PHYSICAL_ENDPOINT_PROPERTY_PAGE_H_
#define _ROBOTVIEW_PHYSICAL_ENDPOINT_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"
#include "ui/properties/RobotPropertyPage.h"

class QComboBox;
class QLineEdit;
class QSpinBox;

class ROBOTMODELVIEWER_API RobotPhysicalEndpointPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotPhysicalEndpointPropertyPage(QWidget* parent = nullptr);

    bool load(const RobotPropertyPayload& payload) override;
    void clear() override;

private slots:
    void onFieldEdited();

private:
    void setupUi();

    bool loading_ = false;
    RobotPhysicalEndpoint endpoint_;
    QStringList sessionIds_;
    QLineEdit* nameEdit_ = nullptr;
    QComboBox* sessionCombo_ = nullptr;
    QLineEdit* addressEdit_ = nullptr;
    QLineEdit* addressEndEdit_ = nullptr;
    QComboBox* typeCombo_ = nullptr;
    QComboBox* modbusAreaCombo_ = nullptr;
    QSpinBox* pollSpin_ = nullptr;
};

#endif
