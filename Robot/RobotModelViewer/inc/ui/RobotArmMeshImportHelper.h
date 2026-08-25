#ifndef _ROBOTMODELVIEWER_ARM_MESH_IMPORT_HELPER_H_
#define _ROBOTMODELVIEWER_ARM_MESH_IMPORT_HELPER_H_
#include "RobotExport.h"

class ROBOTMODELVIEWER_API RobotArmDevice;

/// 并行预热连杆 mesh 缓存，并根据 mesh 坐标量级解析 URDF meshScale（单次解析）。
void ROBOTMODELVIEWER_API prepareArmMeshesForDisplay(RobotArmDevice& arm);

#endif // _ROBOTMODELVIEWER_ARM_MESH_IMPORT_HELPER_H_
