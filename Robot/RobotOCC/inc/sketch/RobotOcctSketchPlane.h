#ifndef _ROBOTOCC_SKETCH_PLANE_H_
#define _ROBOTOCC_SKETCH_PLANE_H_
#include "RobotExport.h"

#include "part/RobotOcctModelingTypes.h"

#include <gp_Ax3.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

// 草图平面：标准面 / 面参考 / 三点 / 线+角（后两者预留字段）。
struct ROBOTOCC_API RobotOcctSketchPlane
{
    RobotOcctSketchPlaneKind kind = RobotOcctSketchPlaneKind::StandardFront;
    gp_Ax3 placement;

    gp_Pnt facePoint;
    gp_Vec faceNormal;
    gp_Pnt p1;
    gp_Pnt p2;
    gp_Pnt p3;
    double angleDegrees = 0.0;

    static RobotOcctSketchPlane standardPlane(RobotOcctSketchPlaneKind kind);
    gp_Pln toPln() const;
    gp_Ax3 resolvePlacement() const;
};

#endif // _ROBOTOCC_SKETCH_PLANE_H_
