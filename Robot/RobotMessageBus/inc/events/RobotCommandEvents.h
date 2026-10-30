#ifndef _ROBOTMESSAGEBUS_COMMAND_EVENTS_H_

#define _ROBOTMESSAGEBUS_COMMAND_EVENTS_H_

#include "RobotExport.h"



#include "core/RobotTypes.h"



#include <QMetaType>

#include <QString>

#include <vector>



struct RobotCommandImportUrdfRequest

{

    QString urdfPath;

};

Q_DECLARE_METATYPE(RobotCommandImportUrdfRequest)



struct RobotCommandImportUrdfResult

{

    QString armId;

    bool success = false;

    QString errorMessage;

};

Q_DECLARE_METATYPE(RobotCommandImportUrdfResult)



struct RobotCommandTpAppendPolishingTrajectoryRequest

{

    std::vector<Pose6d> approachMm;

    std::vector<Pose6d> machiningMm;

    std::vector<Pose6d> retractMm;

};

Q_DECLARE_METATYPE(RobotCommandTpAppendPolishingTrajectoryRequest)



struct RobotCommandTpPreviewPathRequest

{

    std::vector<Pose6d> posesMm;

    bool showAxisX = true;

    bool showAxisY = true;

    bool showAxisZ = true;

    bool showPathLines = true;

};

Q_DECLARE_METATYPE(RobotCommandTpPreviewPathRequest)



struct RobotCommandTpPreviewPathResult

{

    std::vector<Pose6d> posesMm;

    bool showAxisX = true;

    bool showAxisY = true;

    bool showAxisZ = true;

    bool showPathLines = true;

};

Q_DECLARE_METATYPE(RobotCommandTpPreviewPathResult)



struct RobotCommandTpCadFeaturePickRequest

{

    int pickKind = 0;

    bool continuous = false;

};

Q_DECLARE_METATYPE(RobotCommandTpCadFeaturePickRequest)



struct RobotCommandTpCadFeaturePicked

{

    QString modelId;

    int edgeIndex = -1;

    int faceIndex = -1;

};

Q_DECLARE_METATYPE(RobotCommandTpCadFeaturePicked)



struct RobotCommandHandEyeClearPointCloudRequest

{

    bool clearAll = true;

};

Q_DECLARE_METATYPE(RobotCommandHandEyeClearPointCloudRequest)



struct RobotCommandImportPointCloudRequest

{

};

Q_DECLARE_METATYPE(RobotCommandImportPointCloudRequest)



struct RobotCommandImportCadModelRequest

{

};

Q_DECLARE_METATYPE(RobotCommandImportCadModelRequest)



struct RobotCommandExportPointCloudRequest

{

};

Q_DECLARE_METATYPE(RobotCommandExportPointCloudRequest)



#endif

