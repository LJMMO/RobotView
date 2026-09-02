#ifndef _ROBOTAPPLICATIONSERVICES_ARM_SERVICE_H_
#define _ROBOTAPPLICATIONSERVICES_ARM_SERVICE_H_
#include "RobotExport.h"

#include <functional>
#include <memory>

#include <QString>

class RobotApplicationState;
class RobotArmDevice;
class RobotServiceContext;
struct RobotArmJointState;

class ROBOTAPPLICATIONSERVICES_API RobotArmService
{
public:
    void setApplicationState(RobotApplicationState* state) { applicationState_ = state; }
    RobotApplicationState* applicationState() const { return applicationState_; }

    void setActiveArmIdProvider(std::function<QString()> provider) { activeArmIdProvider_ = std::move(provider); }
    QString activeArmId() const { return activeArmIdProvider_ ? activeArmIdProvider_() : QString(); }

    std::shared_ptr<RobotArmDevice> activeArm() const;
    std::shared_ptr<RobotArmDevice> armDevice(const QString& armId) const;

    bool commitJointState(const RobotArmJointState& state, RobotServiceContext& context);

private:
    RobotApplicationState* applicationState_ = nullptr;
    std::function<QString()> activeArmIdProvider_;
};

#endif
