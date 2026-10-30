#ifndef _ROBOTMODELVIEWER_PLY_POINT_CLOUD_WRITER_H_
#define _ROBOTMODELVIEWER_PLY_POINT_CLOUD_WRITER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"

#include <QByteArray>
#include <QString>

class ROBOTMODELVIEWER_API RobotPlyPointCloudWriter
{
public:
    static bool save(
        const QString& filePath,
        const RobotColoredPointCloud& cloud,
        QString& errorMessage);

    // 生成 binary_little_endian PLY 字节流，用于内嵌到 .jun 工程包。
    static bool saveToData(
        const RobotColoredPointCloud& cloud,
        QByteArray& outData,
        QString& errorMessage);
};

#endif // _ROBOTMODELVIEWER_PLY_POINT_CLOUD_WRITER_H_
