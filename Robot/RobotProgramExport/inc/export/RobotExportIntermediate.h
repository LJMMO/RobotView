#ifndef _ROBOTPROGRAMEXPORT_EXPORT_INTERMEDIATE_H_
#define _ROBOTPROGRAMEXPORT_EXPORT_INTERMEDIATE_H_
#include "RobotExport.h"

#include <QString>
#include <QStringList>
#include <QVector>

struct ROBOTPROGRAMEXPORT_API RobotExportPose
{
    double xMm = 0.0;
    double yMm = 0.0;
    double zMm = 0.0;
    double wDeg = 0.0;
    double pDeg = 0.0;
    double rDeg = 0.0;
};

struct ROBOTPROGRAMEXPORT_API RobotExportInstruction
{
    QString op;
    QString text;
    bool comment = false;
    /// RobotView 源指令类型（P2P / Linear / Circular / Wait / On / Off / Call）。
    QString sourceType;
    QString sourceName;
    /// 程序树路径，如 "0/2/1"。
    QString sourcePath;
    QString sceneObjectId;
    QString viaSceneObjectId;
    RobotExportPose pose;
    RobotExportPose viaPose;
    QVector<double> jointsDeg;
    QVector<double> viaJointsDeg;
    int timeMs = 0;
    QString signal;
    int signalValue = 0;
    QString calledProgramId;
    QString calledProgramName;
    int frameId = 0;
    QString frameName;
    RobotExportPose framePose;
    int toolId = 0;
    QString toolName;
    RobotExportPose toolPose;
};

struct ROBOTPROGRAMEXPORT_API RobotExportProgram
{
    QString id;
    QString name;
    bool isMain = false;
    QVector<RobotExportInstruction> instructions;
};

struct ROBOTPROGRAMEXPORT_API RobotExportPostOptions
{
    double jointSpeedPercent = 20.0;
    double linearSpeedMmSec = 500.0;
    double zoneMm = -1.0;
};

struct ROBOTPROGRAMEXPORT_API RobotExportJob
{
    int schemaVersion = 2;
    QString exportedAtIso;
    QString sourceArmDeviceId;
    QString robotName;
    int axes = 6;
    QStringList axesType;
    /// 后处理器 id，如 fanuc_r30ia / kuka_krc4。
    QString postProcessorId;
    QString postModule;
    QString postClass = QStringLiteral("RobotPost");
    RobotExportPostOptions postOptions;
    RobotExportPose frame;
    int frameId = 0;
    QString frameName = QStringLiteral("World");
    RobotExportPose tool;
    int toolId = 1;
    QString toolName = QStringLiteral("Tool0");
    QVector<RobotExportProgram> programs;
};

#endif // _ROBOTPROGRAMEXPORT_EXPORT_INTERMEDIATE_H_
