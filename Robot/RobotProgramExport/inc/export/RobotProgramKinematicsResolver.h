#ifndef _ROBOTPROGRAMEXPORT_KINEMATICS_RESOLVER_H_

#define _ROBOTPROGRAMEXPORT_KINEMATICS_RESOLVER_H_

#include "RobotExport.h"



#include "core/RobotTypes.h"

#include "export/RobotExportIntermediate.h"

#include "simulation/RobotMotionInstruction.h"

#include "simulation/RobotArmFrameSet.h"

#include "simulation/RobotProgramFrameContext.h"



#include <memory>

#include <vector>



class RobotArmDevice;



class ROBOTPROGRAMEXPORT_API RobotProgramKinematicsResolver

{

public:

    explicit RobotProgramKinematicsResolver(

        std::shared_ptr<RobotArmDevice> arm,

        const RobotArmFrameSet& frameSet = RobotArmFrameSet::createDefault());



    void resetFrameContext();

    bool applyFrameInstruction(const RobotMotionInstruction& instruction);



    bool resolvePose(

        const Pose6d& poseMm,

        QVector<double>* jointsDeg,

        QString* errorMessage) const;



    bool resolveInstruction(

        const RobotMotionInstruction& instruction,

        RobotExportInstruction* exportInstruction,

        QString* errorMessage) const;



    static RobotExportPose poseToExportPose(const Pose6d& poseMm);



private:

    std::shared_ptr<RobotArmDevice> arm_;

    RobotArmFrameSet frameSet_;

    RobotProgramFrameContext frameContext_;

};



#endif // _ROBOTPROGRAMEXPORT_KINEMATICS_RESOLVER_H_

