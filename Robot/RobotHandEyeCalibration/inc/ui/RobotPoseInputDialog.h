#ifndef _ROBOTVIEW_ROBOT_POSE_INPUT_DIALOG_H_
#define _ROBOTVIEW_ROBOT_POSE_INPUT_DIALOG_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"

#include <QDialog>

class QDoubleSpinBox;
class QLabel;

class ROBOTHANDEYECALIBRATION_API RobotPoseInputDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotPoseInputDialog(const QString& imagePath, const Pose6d& initialPose, QWidget* parent = nullptr);

    Pose6d pose() const;

private:
    QDoubleSpinBox* poseXSpin_ = nullptr;
    QDoubleSpinBox* poseYSpin_ = nullptr;
    QDoubleSpinBox* poseZSpin_ = nullptr;
    QDoubleSpinBox* poseRxSpin_ = nullptr;
    QDoubleSpinBox* poseRySpin_ = nullptr;
    QDoubleSpinBox* poseRzSpin_ = nullptr;
};

#endif // _ROBOTVIEW_ROBOT_POSE_INPUT_DIALOG_H_
