#include "sketch/RobotOcctSketchPlane.h"

#include <cmath>

#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

RobotOcctSketchPlane RobotOcctSketchPlane::standardPlane(RobotOcctSketchPlaneKind kind)
{
    RobotOcctSketchPlane plane;
    plane.kind = kind;
    switch (kind)
    {
    case RobotOcctSketchPlaneKind::StandardTop:
        plane.placement = gp_Ax3(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0), gp_Dir(1.0, 0.0, 0.0));
        break;
    case RobotOcctSketchPlaneKind::StandardRight:
        plane.placement = gp_Ax3(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0));
        break;
    case RobotOcctSketchPlaneKind::StandardFront:
    default:
        plane.placement = gp_Ax3(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
        break;
    }
    return plane;
}

gp_Ax3 RobotOcctSketchPlane::resolvePlacement() const
{
    switch (kind)
    {
    case RobotOcctSketchPlaneKind::FaceReference:
    {
        gp_Vec normal = faceNormal;
        if (normal.Magnitude() <= 1.0e-9)
        {
            return placement;
        }
        normal.Normalize();
        gp_Vec helper = std::abs(normal.Z()) < 0.9 ? gp_Vec(0.0, 0.0, 1.0) : gp_Vec(0.0, 1.0, 0.0);
        gp_Vec xDir = helper.Crossed(normal);
        if (xDir.Magnitude() <= 1.0e-9)
        {
            xDir = gp_Vec(1.0, 0.0, 0.0);
        }
        xDir.Normalize();
        return gp_Ax3(facePoint, gp_Dir(normal), gp_Dir(xDir));
    }
    case RobotOcctSketchPlaneKind::ThreePoint:
    {
        gp_Vec xDir(gp_Vec(p1, p2));
        gp_Vec normal = gp_Vec(p1, p3).Crossed(xDir);
        if (normal.Magnitude() <= 1.0e-9 || xDir.Magnitude() <= 1.0e-9)
        {
            return placement;
        }
        normal.Normalize();
        xDir.Normalize();
        return gp_Ax3(p1, gp_Dir(normal), gp_Dir(xDir));
    }
    case RobotOcctSketchPlaneKind::LineAndAngle:
    case RobotOcctSketchPlaneKind::StandardFront:
    case RobotOcctSketchPlaneKind::StandardTop:
    case RobotOcctSketchPlaneKind::StandardRight:
    default:
        return placement;
    }
}

gp_Pln RobotOcctSketchPlane::toPln() const
{
    return gp_Pln(resolvePlacement());
}
