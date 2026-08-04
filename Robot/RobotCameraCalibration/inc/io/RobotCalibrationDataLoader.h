#ifndef _ROBOTCAMERACALIBRATION_CALIBRATION_DATA_LOADER_H_
#define _ROBOTCAMERACALIBRATION_CALIBRATION_DATA_LOADER_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"

#include <QMap>
#include <QString>
#include <QStringList>

class ROBOTCAMERACALIBRATION_API RobotCalibrationDataLoader
{
public:
    static QString folderDataFilePath(const QString& folderPath);
    static QString globalBindingsFilePath();

    static bool loadFromFolder(
        const QString& folderPath,
        QMap<QString, Pose6d>& bindingsByImagePath,
        QString& message);

    static bool saveToFolder(
        const QString& folderPath,
        const QStringList& imagePaths,
        const QMap<QString, Pose6d>& bindingsByImagePath,
        QString& message);

    static bool loadGlobalBindings(QMap<QString, Pose6d>& bindingsByImagePath, QString& message);
    static bool saveGlobalBindings(const QMap<QString, Pose6d>& bindingsByImagePath, QString& message);
};

#endif // _ROBOTCAMERACALIBRATION_CALIBRATION_DATA_LOADER_H_
