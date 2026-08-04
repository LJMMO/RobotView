#ifndef _ROBOTMODELVIEWER_PLY_POINT_CLOUD_LOADER_H_
#define _ROBOTMODELVIEWER_PLY_POINT_CLOUD_LOADER_H_
#include "RobotExport.h"

#include "core/RobotColoredPointCloud.h"

#include <QByteArray>
#include <QString>

// PLY 点云长度单位。场景显示为 mm，但 RobotColoredPointCloud 约定存 SI 米，
// 进入 OSG 时再 metersToScene()。文件导入时需先归一到米。
enum class RobotPlyLengthUnit
{
    Auto,
    Millimeters,
    Meters
};

class ROBOTMODELVIEWER_API RobotPlyPointCloudLoader
{
public:
    // 从文件加载。normalizeToMeters=true 时按 mm/米检测并归一到米（供视口导入）。
    static bool load(
        const QString& filePath,
        RobotColoredPointCloud& cloud,
        QString& errorMessage,
        bool normalizeToMeters = true,
        QString* unitMessage = nullptr);

    // 从内存中的 PLY 字节流解析。默认不做单位换算（.jun 内嵌点云已是米）。
    static bool loadFromData(
        const QByteArray& fileData,
        RobotColoredPointCloud& cloud,
        QString& errorMessage,
        bool normalizeToMeters = false,
        QString* unitMessage = nullptr);

    // 将导入的点云归一到米：mm 则 ×0.001，米则保持。返回说明文案（供日志）。
    static QString normalizeImportedCloudToMeters(
        RobotColoredPointCloud& cloud,
        const QByteArray& plyHeaderOrFileData = QByteArray(),
        RobotPlyLengthUnit preferredUnit = RobotPlyLengthUnit::Auto);
};

#endif // _ROBOTMODELVIEWER_PLY_POINT_CLOUD_LOADER_H_
