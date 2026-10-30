#ifndef _ROBOTKINEMATICS_URDF_MESH_SCALE_H_
#define _ROBOTKINEMATICS_URDF_MESH_SCALE_H_
#include "RobotExport.h"

#include "model/RobotArmLinkVisual.h"

#include <array>

// meshScale 为模型单位 → 毫米。URDF 文件中的 scale 在导入时已乘 1000。
namespace RobotUrdfMeshScale
{
    // 扫描 OBJ 顶点坐标最大绝对值（不加载完整网格）
    ROBOTKINEMATICS_API double probeObjMaxAbsCoordinate(const QString& meshPath);

    // 未在 URDF 中写 scale 时，按顶点量级得到模型单位 → 毫米。已指定则直接返回。
    ROBOTKINEMATICS_API std::array<double, 3> resolveMeshScaleToMm(const RobotArmLinkVisual& visual);

    // 把解析结果写回 visual.meshScale，并标记 meshScaleSpecified。
    ROBOTKINEMATICS_API void resolveLinkVisualMeshScale(RobotArmLinkVisual& visual);
}

#endif // _ROBOTKINEMATICS_URDF_MESH_SCALE_H_
