#ifndef _ROBOTVIEW_SIGNAL_BINDING_PROPERTY_PAGE_H_
#define _ROBOTVIEW_SIGNAL_BINDING_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "comm/RobotCommTypes.h"
#include "ui/properties/RobotPropertyPage.h"

class QCheckBox;
class QComboBox;

class ROBOTMODELVIEWER_API RobotSignalBindingPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotSignalBindingPropertyPage(QWidget* parent = nullptr);

    bool load(const RobotPropertyPayload& payload) override;
    void clear() override;

private slots:
    void onFieldEdited();

private:
    void setupUi();

    bool loading_ = false;
    RobotSignalBinding binding_;
    QStringList objectIds_;
    QComboBox* sourceCombo_ = nullptr;
    QComboBox* targetCombo_ = nullptr;
    QCheckBox* invertCheck_ = nullptr;
};

#endif
