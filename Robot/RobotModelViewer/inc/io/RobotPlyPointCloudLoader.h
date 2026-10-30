#ifndef _ROBOTMODELVIEWER_PLY_POINT_CLOUD_LOADER_H_
#define _ROBOTMODELVIEWER_PLY_POINT_CLOUD_LOADER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"

#include <QByteArray>
#include <QString>

// PLY 点云长度单位。后端存储与场景显示都使用毫米。
// 米制文件在导入时乘 1000；已经是毫米的文件保持原值。
enum class RobotPlyLengthUnit
{
    Auto,
    Millimeters,
    Meters
};

class ROBOTMODELVIEWER_API RobotPlyPointCloudLoader
{
public:
    // 从文件加载。normalizeToMillimeters=true 时把结果收成毫米后存储。
    static bool load(
        const QString& filePath,
        RobotColoredPointCloud& cloud,
        QString& errorMessage,
        bool normalizeToMillimeters = true,
        QString* unitMessage = nullptr);

    // 从内存中的 PLY 字节流解析。normalizeToMillimeters=true 时收成毫米后存储。
    // 先写入临时文件，再由 PCL 读取。
    static bool loadFromData(
        const QByteArray& fileData,
        RobotColoredPointCloud& cloud,
        QString& errorMessage,
        bool normalizeToMillimeters = false,
        QString* unitMessage = nullptr);

    // 将导入的点云收成毫米：米则 ×1000，毫米则保持。返回说明文案（供日志）。
    static QString normalizeImportedCloudToMillimeters(
        RobotColoredPointCloud& cloud,
        const QByteArray& plyHeaderOrFileData = QByteArray(),
        RobotPlyLengthUnit preferredUnit = RobotPlyLengthUnit::Auto);
};

#endif // _ROBOTMODELVIEWER_PLY_POINT_CLOUD_LOADER_H_
