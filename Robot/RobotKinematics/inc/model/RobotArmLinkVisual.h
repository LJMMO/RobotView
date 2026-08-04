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
    // meshScale：模型文件单位 → URDF 米（SI）。mm OBJ 在 URDF 中通常为 0.001，导入时由 RobotUrdfMeshScale 解析。
    std::array<double, 3> meshScale = {1.0, 1.0, 1.0};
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
