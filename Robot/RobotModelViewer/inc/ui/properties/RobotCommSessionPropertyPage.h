#ifndef _ROBOTVIEW_COMM_SESSION_PROPERTY_PAGE_H_
#define _ROBOTVIEW_COMM_SESSION_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"
#include "ui/properties/RobotPropertyPage.h"

class QComboBox;
class QLabel;
class QLineEdit;
class QSpinBox;
class QWidget;

class ROBOTMODELVIEWER_API RobotCommSessionPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotCommSessionPropertyPage(QWidget* parent = nullptr);

    bool load(const RobotPropertyPayload& payload) override;
    void clear() override;

private slots:
    void onFieldEdited();
    void updateFieldVisibility();

private:
    void setupUi();

    bool loading_ = false;
    RobotCommSession session_;
    QLineEdit* nameEdit_ = nullptr;
    QComboBox* driverCombo_ = nullptr;
    QComboBox* roleCombo_ = nullptr;
    QLineEdit* hostEdit_ = nullptr;
    QSpinBox* portSpin_ = nullptr;
    QSpinBox* unitSpin_ = nullptr;
    QComboBox* plcCombo_ = nullptr;
    QWidget* hostRow_ = nullptr;
    QLabel* portLabel_ = nullptr;
    QLabel* roleLabel_ = nullptr;
    QLabel* plcLabel_ = nullptr;
    QLabel* hostLabel_ = nullptr;
};

#endif
