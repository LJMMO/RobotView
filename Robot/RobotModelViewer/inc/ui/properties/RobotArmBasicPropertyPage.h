#ifndef _ROBOTVIEW_ARM_BASIC_PROPERTY_PAGE_H_

#define _ROBOTVIEW_ARM_BASIC_PROPERTY_PAGE_H_

#include "RobotExport.h"



#include "core/RobotTypes.h"

#include "ui/properties/RobotPropertyPage.h"



#include <memory>



class QLabel;

class RobotArmDevice;



class ROBOTMODELVIEWER_API RobotArmBasicPropertyPage : public RobotPropertyPage

{

    Q_OBJECT



public:

    explicit RobotArmBasicPropertyPage(QWidget* parent = nullptr);



    bool load(const RobotPropertyPayload& payload) override;

    bool refresh(const RobotPropertyPayload& payload) override;

    void clear() override;



private:

    void setupUi();

    void updateEndEffector(const Pose6d& poseMm);



    QLabel* nameValue_ = nullptr;

    QLabel* endEffectorValue_ = nullptr;

};



#endif

