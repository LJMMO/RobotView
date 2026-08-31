#include "ui/properties/RobotArmFramePropertyPage.h"

#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyPageRegistration.h"

#include "core/RobotTypes.h"

#include "simulation/RobotArmFrameKinematics.h"

#include "simulation/RobotArmFrameSet.h"

#include "ui/properties/RobotPropertyFormUtils.h"



#include <QDoubleSpinBox>

#include <QFormLayout>

#include <QLabel>

#include <QLineEdit>

#include <QVBoxLayout>



using namespace RobotPropertyFormUtils;



namespace

{

constexpr double kMetersToMillimeters = 1000.0;



QDoubleSpinBox* makeMillimeterSpin(QWidget* parent, double min, double max)

{

    auto* spin = new QDoubleSpinBox(parent);

    spin->setRange(min, max);

    spin->setDecimals(3);

    spin->setSingleStep(1.0);

    spin->setSuffix(QStringLiteral(" mm"));

    spin->setKeyboardTracking(false);

    return spin;

}



QDoubleSpinBox* makeDegreesSpin(QWidget* parent)

{

    auto* spin = new QDoubleSpinBox(parent);

    spin->setRange(-360.0, 360.0);

    spin->setDecimals(2);

    spin->setSingleStep(1.0);

    spin->setSuffix(QStringLiteral(" deg"));

    spin->setKeyboardTracking(false);

    return spin;

}

} // namespace



ROBOT_REGISTER_PROPERTY_PAGE("armFrame", RobotArmFramePropertyPage)

RobotArmFramePropertyPage::RobotArmFramePropertyPage(QWidget* parent)

    : RobotPropertyPage(RobotPropertyPageIds::ArmFrame, tr("坐标系"), parent)

{

    setupUi();

}



QString RobotArmFramePropertyPage::title() const

{

    return tr("%1 属性").arg(robotArmFrameKindLabel(entry_.kind));

}



void RobotArmFramePropertyPage::setupUi()

{

    auto* root = new QVBoxLayout(this);

    root->setContentsMargins(0, 0, 0, 0);



    auto* formHost = new QWidget(this);

    auto* form = new QFormLayout(formHost);

    form->setContentsMargins(0, 0, 0, 0);

    form->setSpacing(10);

    form->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);



    kindValue_ = createValueLabel(formHost);

    nameEdit_ = new QLineEdit(formHost);

    controllerIndexEdit_ = new QLineEdit(formHost);

    toolHintLabel_ = createValueLabel(formHost);

    toolHintLabel_->setWordWrap(true);

    xSpin_ = makeMillimeterSpin(formHost, -100000.0, 100000.0);

    ySpin_ = makeMillimeterSpin(formHost, -100000.0, 100000.0);

    zSpin_ = makeMillimeterSpin(formHost, -100000.0, 100000.0);

    rxSpin_ = makeDegreesSpin(formHost);

    rySpin_ = makeDegreesSpin(formHost);

    rzSpin_ = makeDegreesSpin(formHost);



    form->addRow(createFieldLabel(tr("类型"), formHost), kindValue_);

    form->addRow(createFieldLabel(tr("名称"), formHost), nameEdit_);

    form->addRow(createFieldLabel(tr("控制器编号"), formHost), controllerIndexEdit_);

    form->addRow(createFieldLabel(tr("说明"), formHost), toolHintLabel_);

    form->addRow(createFieldLabel(tr("X"), formHost), xSpin_);

    form->addRow(createFieldLabel(tr("Y"), formHost), ySpin_);

    form->addRow(createFieldLabel(tr("Z"), formHost), zSpin_);

    form->addRow(createFieldLabel(tr("Rx"), formHost), rxSpin_);

    form->addRow(createFieldLabel(tr("Ry"), formHost), rySpin_);

    form->addRow(createFieldLabel(tr("Rz"), formHost), rzSpin_);

    root->addWidget(formHost);

    root->addStretch();



    connect(nameEdit_, &QLineEdit::editingFinished, this, &RobotArmFramePropertyPage::onFieldEdited);

    connect(controllerIndexEdit_, &QLineEdit::editingFinished, this, &RobotArmFramePropertyPage::onFieldEdited);

    const auto hookSpin = [this](QDoubleSpinBox* spin) {

        connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this]() {

            if (!loading_)

            {

                onFieldEdited();

            }

        });

    };

    hookSpin(xSpin_);

    hookSpin(ySpin_);

    hookSpin(zSpin_);

    hookSpin(rxSpin_);

    hookSpin(rySpin_);

    hookSpin(rzSpin_);

}



void RobotArmFramePropertyPage::updatePoseFieldVisibility()

{

    const bool isTool = entry_.kind == RobotArmFrameKind::Tool;

    const bool editableTool = RobotArmFrameKinematics::isToolPoseEditable(entry_);

    toolHintLabel_->setVisible(isTool);

    if (isTool)

    {

        toolHintLabel_->setText(

            editableTool

                ? tr("相对法兰偏置 (mm / deg)")

                : tr("Tool0 与机械臂末端法兰重合，偏置不可编辑。"));

    }

    xSpin_->setEnabled(!isTool || editableTool);

    ySpin_->setEnabled(!isTool || editableTool);

    zSpin_->setEnabled(!isTool || editableTool);

    rxSpin_->setEnabled(!isTool || editableTool);

    rySpin_->setEnabled(!isTool || editableTool);

    rzSpin_->setEnabled(!isTool || editableTool);

}



bool RobotArmFramePropertyPage::load(const RobotPropertyPayload& payload)

{

    RobotArmFrameEntry entry;

    if (!payload.tryGet(entry))

    {

        return false;

    }



    loading_ = true;

    entry_ = entry;

    kindValue_->setText(robotArmFrameKindLabel(entry.kind));

    nameEdit_->setText(entry.name);

    controllerIndexEdit_->setText(QString::number(entry.controllerIndex));



    const Pose6d& pose = entry.kind == RobotArmFrameKind::Tool ? entry.poseInFlange : entry.poseInWorld;

    xSpin_->setValue(pose.x * kMetersToMillimeters);

    ySpin_->setValue(pose.y * kMetersToMillimeters);

    zSpin_->setValue(pose.z * kMetersToMillimeters);

    rxSpin_->setValue(pose.rx);

    rySpin_->setValue(pose.ry);

    rzSpin_->setValue(pose.rz);

    updatePoseFieldVisibility();

    setTitle(tr("%1 属性").arg(robotArmFrameKindLabel(entry_.kind)));

    loading_ = false;

    return true;

}



void RobotArmFramePropertyPage::clear()

{

    loading_ = true;

    entry_ = RobotArmFrameEntry{};

    kindValue_->clear();

    nameEdit_->clear();

    controllerIndexEdit_->clear();

    toolHintLabel_->clear();

    xSpin_->setValue(0.0);

    ySpin_->setValue(0.0);

    zSpin_->setValue(0.0);

    rxSpin_->setValue(0.0);

    rySpin_->setValue(0.0);

    rzSpin_->setValue(0.0);

    updatePoseFieldVisibility();

    loading_ = false;

}



RobotArmFrameEntry RobotArmFramePropertyPage::collectEntry() const

{

    RobotArmFrameEntry entry = entry_;

    entry.name = nameEdit_->text().trimmed();

    entry.controllerIndex = controllerIndexEdit_->text().toInt();



    Pose6d pose;

    pose.x = xSpin_->value() / kMetersToMillimeters;

    pose.y = ySpin_->value() / kMetersToMillimeters;

    pose.z = zSpin_->value() / kMetersToMillimeters;

    pose.rx = rxSpin_->value();

    pose.ry = rySpin_->value();

    pose.rz = rzSpin_->value();



    if (entry.kind == RobotArmFrameKind::Tool)

    {

        if (RobotArmFrameKinematics::isDefaultToolFrame(entry))

        {

            entry.poseInFlange = Pose6d{};

        }

        else

        {

            entry.poseInFlange = pose;

        }

        entry.poseInWorld = Pose6d{};

    }

    else

    {

        entry.poseInWorld = pose;

    }

    return entry;

}



void RobotArmFramePropertyPage::onFieldEdited()

{

    if (loading_ || entry_.id.isEmpty())

    {

        return;

    }

    emit committed(RobotPropertyPayload::make(RobotPropertyPageIds::ArmFrame, collectEntry()));

}

