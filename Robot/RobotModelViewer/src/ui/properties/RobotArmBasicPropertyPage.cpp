#include "ui/properties/RobotArmBasicPropertyPage.h"



#include "core/RobotTypes.h"

#include "device/RobotArmDevice.h"

#include "ui/properties/RobotPropertyFormUtils.h"



#include <QFormLayout>

#include <QLabel>

#include <QVBoxLayout>



using namespace RobotPropertyFormUtils;



namespace

{

constexpr double kMetersToMillimeters = 1000.0;



QString formatEndEffectorText(const Pose6d& pose)

{

    return QStringLiteral("X=%1 Y=%2 Z=%3 mm; Rx=%4 Ry=%5 Rz=%6°")

        .arg(pose.x * kMetersToMillimeters, 0, 'f', 2)

        .arg(pose.y * kMetersToMillimeters, 0, 'f', 2)

        .arg(pose.z * kMetersToMillimeters, 0, 'f', 2)

        .arg(pose.rx, 0, 'f', 2)

        .arg(pose.ry, 0, 'f', 2)

        .arg(pose.rz, 0, 'f', 2);

}

} // namespace



RobotArmBasicPropertyPage::RobotArmBasicPropertyPage(QWidget* parent)

    : RobotPropertyPage(parent)

{

    setupUi();

}



QString RobotArmBasicPropertyPage::title() const

{

    return tr("机械臂基础属性");

}



void RobotArmBasicPropertyPage::setupUi()

{

    auto* root = new QVBoxLayout(this);

    root->setContentsMargins(0, 0, 0, 0);



    auto* formHost = new QWidget(this);

    auto* form = new QFormLayout(formHost);

    form->setContentsMargins(0, 0, 0, 0);

    form->setSpacing(10);

    form->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);



    nameValue_ = createValueLabel(formHost);

    endEffectorValue_ = createValueLabel(formHost);

    endEffectorValue_->setWordWrap(true);



    form->addRow(createFieldLabel(tr("设备"), formHost), nameValue_);

    form->addRow(createFieldLabel(tr("TCP 位姿"), formHost), endEffectorValue_);

    root->addWidget(formHost);

    root->addStretch();

}



void RobotArmBasicPropertyPage::load(const std::shared_ptr<RobotArmDevice>& arm)

{

    if (!arm)

    {

        clear();

        return;

    }



    nameValue_->setText(arm->name());

}



void RobotArmBasicPropertyPage::updateEndEffector(const Pose6d& poseMeters)

{

    if (endEffectorValue_)

    {

        endEffectorValue_->setText(formatEndEffectorText(poseMeters));

    }

}



void RobotArmBasicPropertyPage::clear()

{

    if (nameValue_)

    {

        nameValue_->clear();

    }

    if (endEffectorValue_)

    {

        endEffectorValue_->clear();

    }

}

