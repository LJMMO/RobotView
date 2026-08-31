#ifndef _ROBOTVIEW_VIRTUAL_SIGNAL_PROPERTY_PAGE_H_

#define _ROBOTVIEW_VIRTUAL_SIGNAL_PROPERTY_PAGE_H_

#include "RobotExport.h"



#include "comm/RobotCommTypes.h"

#include "ui/properties/RobotPropertyPage.h"

#include "ui/properties/RobotPropertyPayloadTypes.h"



class QComboBox;

class QLineEdit;

class QTextEdit;



class ROBOTMODELVIEWER_API RobotVirtualSignalPropertyPage : public RobotPropertyPage

{

    Q_OBJECT



public:

    explicit RobotVirtualSignalPropertyPage(QWidget* parent = nullptr);



    bool load(const RobotPropertyPayload& payload) override;

    void clear() override;



private slots:

    void onFieldEdited();



private:

    void setupUi();

    void refreshArmCombo();



    bool loading_ = false;

    RobotVirtualSignal signal_;

    QStringList armIds_;

    QStringList armNames_;

    QLineEdit* nameEdit_ = nullptr;

    QLineEdit* originEdit_ = nullptr;

    QLineEdit* sourceRefEdit_ = nullptr;

    QComboBox* armCombo_ = nullptr;

    QComboBox* typeCombo_ = nullptr;

    QLineEdit* addressEdit_ = nullptr;

    QLineEdit* addressEndEdit_ = nullptr;

    QTextEdit* descriptionEdit_ = nullptr;

};



#endif

