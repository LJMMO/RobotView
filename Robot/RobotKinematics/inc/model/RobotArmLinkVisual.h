#ifndef _ROBOTKINEMATICS_ARM_LINK_VISUAL_H_
#define _ROBOTKINEMATICS_ARM_LINK_VISUAL_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"

#include <QString>

#include <array>

enum class RobotArmVisualPrimitive
{
    None = 0,
    Cylinder,
    Mesh
};

struct ROBOTKINEMATICS_API RobotArmLinkVisual
{
    QString linkName;
    QString meshPath;
    RobotTransform3d meshOrigin = RobotTransform3d::identity();
    // meshScale：模型文件单位 → 毫米。URDF 里的 scale 在导入时乘 1000。
    // 未写 scale 时 meshScaleSpecified 为 false，由坐标量级补成 1（毫米网格）或 1000（米网格）。
    // lengthVisual、cylinderRadius、meshOrigin 平移在导入后已是毫米。
    std::array<double, 3> meshScale = {1.0, 1.0, 1.0};
    bool meshScaleSpecified = false;
    double lengthVisual = 0.0;
    double cylinderRadius = 0.0;
    RobotArmVisualPrimitive primitive = RobotArmVisualPrimitive::None;
    bool hasMesh = false;

    // URDF <material>/<color rgba="r g b a"/>；未指定时 hasColor=false。
    bool hasColor = false;
    std::array<double, 4> colorRgba = {0.7, 0.7, 0.7, 1.0};

    bool hasRenderableGeometry() const
    {
        return hasMesh ||
               (primitive == RobotArmVisualPrimitive::Cylinder &&
                lengthVisual > 0.0 &&
                cylinderRadius > 0.0);
    }
};

#endif // _ROBOTKINEMATICS_ARM_LINK_VISUAL_H_
