#ifndef _ROBOTVIEW_ARM_BASIC_PROPERTY_PAGE_H_
#define _ROBOTVIEW_ARM_BASIC_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"
#include "ui/properties/RobotPropertyPage.h"

#include <memory>

class QLabel;
class ROBOTKINEMATICS_API RobotArmDevice;

/// 机械臂基础属性页：设备信息与末端位姿（UF/UT 在右侧「机械臂属性」面板）。
class ROBOTMODELVIEWER_API RobotArmBasicPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotArmBasicPropertyPage(QWidget* parent = nullptr);

    QString title() const override;
    void load(const std::shared_ptr<RobotArmDevice>& arm);
    void updateEndEffector(const Pose6d& poseMeters);
    void clear() override;

private:
    void setupUi();

    QLabel* nameValue_ = nullptr;
    QLabel* endEffectorValue_ = nullptr;
};

#endif // _ROBOTVIEW_ARM_BASIC_PROPERTY_PAGE_H_
