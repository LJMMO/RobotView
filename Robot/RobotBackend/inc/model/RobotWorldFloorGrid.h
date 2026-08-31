#ifndef _ROBOTBACKEND_WORLD_FLOOR_GRID_H_
#define _ROBOTBACKEND_WORLD_FLOOR_GRID_H_
#include "RobotExport.h"

#include <QString>
#include <QVariantMap>
#include <QMetaType>
#include <algorithm>
#include <cmath>

// 世界地板网格（后端参数，不含 OSG）。
// 数据管理器对象 id：kRobotWorldFloorGridObjectId
inline QString kRobotWorldFloorGridObjectId()
{
    return QStringLiteral("__backend_world_floor__");
}

namespace RobotWorldFloorGridMeta
{
inline QString cellSizeMm() { return QStringLiteral("cellSizeMm"); }
inline QString boundMinX() { return QStringLiteral("boundMinX"); }
inline QString boundMinY() { return QStringLiteral("boundMinY"); }
inline QString boundMaxX() { return QStringLiteral("boundMaxX"); }
inline QString boundMaxY() { return QStringLiteral("boundMaxY"); }
inline QString cellCountX() { return QStringLiteral("cellCountX"); }
inline QString cellCountY() { return QStringLiteral("cellCountY"); }
inline QString visible() { return QStringLiteral("visible"); }
}

// 纯头文件参数类型，勿加 ROBOTBACKEND_API（否则客户端会 dllimport 不存在的导出符号）。
struct RobotWorldFloorGridParams
{
    double cellSizeMm = 100.0;
    double boundMinX = -1000.0;
    double boundMinY = -1000.0;
    double boundMaxX = 1000.0;
    double boundMaxY = 1000.0;
    bool visible = true;

    int cellCountX() const
    {
        if (cellSizeMm <= 1e-6)
        {
            return 1;
        }
        return std::max(1, static_cast<int>(std::lround((boundMaxX - boundMinX) / cellSizeMm)));
    }

    int cellCountY() const
    {
        if (cellSizeMm <= 1e-6)
        {
            return 1;
        }
        return std::max(1, static_cast<int>(std::lround((boundMaxY - boundMinY) / cellSizeMm)));
    }

    void setCellCountX(int count)
    {
        const int safeCount = std::max(1, count);
        const double center = 0.5 * (boundMinX + boundMaxX);
        const double half = 0.5 * static_cast<double>(safeCount) * std::max(cellSizeMm, 1.0);
        boundMinX = center - half;
        boundMaxX = center + half;
    }

    void setCellCountY(int count)
    {
        const int safeCount = std::max(1, count);
        const double center = 0.5 * (boundMinY + boundMaxY);
        const double half = 0.5 * static_cast<double>(safeCount) * std::max(cellSizeMm, 1.0);
        boundMinY = center - half;
        boundMaxY = center + half;
    }

    void normalize()
    {
        cellSizeMm = std::max(1.0, cellSizeMm);
        if (boundMaxX < boundMinX)
        {
            std::swap(boundMaxX, boundMinX);
        }
        if (boundMaxY < boundMinY)
        {
            std::swap(boundMaxY, boundMinY);
        }
        if (boundMaxX - boundMinX < cellSizeMm)
        {
            const double center = 0.5 * (boundMinX + boundMaxX);
            boundMinX = center - 0.5 * cellSizeMm;
            boundMaxX = center + 0.5 * cellSizeMm;
        }
        if (boundMaxY - boundMinY < cellSizeMm)
        {
            const double center = 0.5 * (boundMinY + boundMaxY);
            boundMinY = center - 0.5 * cellSizeMm;
            boundMaxY = center + 0.5 * cellSizeMm;
        }
    }

    QVariantMap toMetadata() const
    {
        QVariantMap metadata;
        metadata.insert(RobotWorldFloorGridMeta::cellSizeMm(), cellSizeMm);
        metadata.insert(RobotWorldFloorGridMeta::boundMinX(), boundMinX);
        metadata.insert(RobotWorldFloorGridMeta::boundMinY(), boundMinY);
        metadata.insert(RobotWorldFloorGridMeta::boundMaxX(), boundMaxX);
        metadata.insert(RobotWorldFloorGridMeta::boundMaxY(), boundMaxY);
        metadata.insert(RobotWorldFloorGridMeta::cellCountX(), cellCountX());
        metadata.insert(RobotWorldFloorGridMeta::cellCountY(), cellCountY());
        metadata.insert(RobotWorldFloorGridMeta::visible(), visible);
        return metadata;
    }

    static RobotWorldFloorGridParams fromMetadata(const QVariantMap& metadata)
    {
        RobotWorldFloorGridParams params;
        params.cellSizeMm = metadata.value(RobotWorldFloorGridMeta::cellSizeMm(), 100.0).toDouble();
        params.boundMinX = metadata.value(RobotWorldFloorGridMeta::boundMinX(), -1000.0).toDouble();
        params.boundMinY = metadata.value(RobotWorldFloorGridMeta::boundMinY(), -1000.0).toDouble();
        params.boundMaxX = metadata.value(RobotWorldFloorGridMeta::boundMaxX(), 1000.0).toDouble();
        params.boundMaxY = metadata.value(RobotWorldFloorGridMeta::boundMaxY(), 1000.0).toDouble();
        params.visible = metadata.value(RobotWorldFloorGridMeta::visible(), true).toBool();

        // 边界为权威；仅在缺少边界时用格数重建。
        const bool hasBounds = metadata.contains(RobotWorldFloorGridMeta::boundMinX()) &&
            metadata.contains(RobotWorldFloorGridMeta::boundMaxX()) &&
            metadata.contains(RobotWorldFloorGridMeta::boundMinY()) &&
            metadata.contains(RobotWorldFloorGridMeta::boundMaxY());
        if (!hasBounds)
        {
            if (metadata.contains(RobotWorldFloorGridMeta::cellCountX()))
            {
                params.setCellCountX(metadata.value(RobotWorldFloorGridMeta::cellCountX()).toInt());
            }
            if (metadata.contains(RobotWorldFloorGridMeta::cellCountY()))
            {
                params.setCellCountY(metadata.value(RobotWorldFloorGridMeta::cellCountY()).toInt());
            }
        }
        params.normalize();
        return params;
    }
};

Q_DECLARE_METATYPE(RobotWorldFloorGridParams)

#endif // _ROBOTBACKEND_WORLD_FLOOR_GRID_H_
