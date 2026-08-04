#ifndef _ROBOTKINEMATICS_URDF_MESH_SCALE_H_
#define _ROBOTKINEMATICS_URDF_MESH_SCALE_H_
#include "RobotExport.h"

#include "model/RobotArmLinkVisual.h"

#include <array>

// URDF 关节/连杆位姿为 SI 米；设备库 OBJ/STL 网格通常为 mm。
namespace RobotUrdfMeshScale
{
    // URDF mesh scale：模型单位 → 米（mm 网格对应 0.001）
    constexpr double kMillimeterToUrdfMeter = 0.001;

    ROBOTKINEMATICS_API bool isDefaultMeshScale(const std::array<double, 3>& scale);

    // 扫描 OBJ 顶点坐标最大绝对值（不加载完整网格）
    ROBOTKINEMATICS_API double probeObjMaxAbsCoordinate(const QString& meshPath);

    // 根据 URDF scale 与 OBJ 坐标量级，解析 meshScale（输出：模型单位 → 米）
    ROBOTKINEMATICS_API std::array<double, 3> resolveMeshScaleToUrdfMeters(const RobotArmLinkVisual& visual);

    // 导入阶段：写回 visual.meshScale
    ROBOTKINEMATICS_API void resolveLinkVisualMeshScale(RobotArmLinkVisual& visual);
}

#endif // _ROBOTKINEMATICS_URDF_MESH_SCALE_H_
