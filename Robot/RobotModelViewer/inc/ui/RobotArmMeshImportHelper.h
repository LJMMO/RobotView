#ifndef _ROBOTMODELVIEWER_ARM_MESH_IMPORT_HELPER_H_
#define _ROBOTMODELVIEWER_ARM_MESH_IMPORT_HELPER_H_
#include "RobotExport.h"

class ROBOTMODELVIEWER_API RobotArmDevice;

/// 并行预热连杆 mesh 缓存。未写 URDF scale 时按坐标量级写成模型单位 → 毫米。
void ROBOTMODELVIEWER_API prepareArmMeshesForDisplay(RobotArmDevice& arm);

#endif // _ROBOTMODELVIEWER_ARM_MESH_IMPORT_HELPER_H_
