#include "ui/RobotPoseInputDialog.h"

#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QVBoxLayout>

namespace
{
    QDoubleSpinBox* createPoseSpin(double min, double max, QWidget* parent)
    {
        auto* spin = new QDoubleSpinBox(parent);
        spin->setRange(min, max);
        spin->setDecimals(6);
        spin->setSingleStep(0.0001);
        spin->setKeyboardTracking(false);
        return spin;
    }
}

RobotPoseInputDialog::RobotPoseInputDialog(
    const QString& imagePath,
    const Pose6d& initialPose,
    QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("输入机器人末端位姿"));
    resize(420, 320);

    auto* layout = new QVBoxLayout(this);
    auto* infoLabel = new QLabel(
        tr("请为图像 %1 输入对应的机器人末端位姿。").arg(imagePath),
        this);
    infoLabel->setWordWrap(true);
    layout->addWidget(infoLabel);

    auto* form = new QFormLayout;
    poseXSpin_ = createPoseSpin(-10000, 10000, this);
    poseYSpin_ = createPoseSpin(-10000, 10000, this);
    poseZSpin_ = createPoseSpin(-10000, 10000, this);
    poseRxSpin_ = createPoseSpin(-360, 360, this);
    poseRySpin_ = createPoseSpin(-360, 360, this);
    poseRzSpin_ = createPoseSpin(-360, 360, this);
    poseXSpin_->setValue(initialPose.x);
    poseYSpin_->setValue(initialPose.y);
    poseZSpin_->setValue(initialPose.z);
    poseRxSpin_->setValue(initialPose.rx);
    poseRySpin_->setValue(initialPose.ry);
    poseRzSpin_->setValue(initialPose.rz);

    form->addRow(tr("X (mm):"), poseXSpin_);
    form->addRow(tr("Y (mm):"), poseYSpin_);
    form->addRow(tr("Z (mm):"), poseZSpin_);
    form->addRow(tr("Rx (deg):"), poseRxSpin_);
    form->addRow(tr("Ry (deg):"), poseRySpin_);
    form->addRow(tr("Rz (deg):"), poseRzSpin_);
    layout->addLayout(form);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(buttons);
}

Pose6d RobotPoseInputDialog::pose() const
{
    Pose6d pose;
    pose.x = poseXSpin_->value();
    pose.y = poseYSpin_->value();
    pose.z = poseZSpin_->value();
    pose.rx = poseRxSpin_->value();
    pose.ry = poseRySpin_->value();
    pose.rz = poseRzSpin_->value();
    return pose;
}
