#include "part/RobotOcctQuadraticSurface.h"

#include <TopoDS_Face.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <Geom_BezierSurface.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>

namespace
{
double binomialRatio(int i, int k)
{
    if (k < 0 || k > i || k > 2)
    {
        return 0.0;
    }
    if (k == 0)
    {
        return 1.0;
    }
    if (k == 1)
    {
        return static_cast<double>(i) / 2.0;
    }
    return i == 2 ? 1.0 : 0.0;
}
}

bool RobotOcctQuadraticSurface::buildFace(
    const RobotOcctQuadraticPatch& patch,
    TopoDS_Face& face,
    std::string& errorMessage)
{
    const double du = patch.uMax - patch.uMin;
    const double dv = patch.vMax - patch.vMin;
    if (!(du > 1e-6) || !(dv > 1e-6))
    {
        errorMessage = "二次曲面参数范围过小";
        return false;
    }

    const double u0 = patch.uMin;
    const double v0 = patch.vMin;
    const double a = patch.coefficients[0];
    const double b = patch.coefficients[1];
    const double c = patch.coefficients[2];
    const double d = patch.coefficients[3];
    const double e = patch.coefficients[4];
    const double f = patch.coefficients[5];

    // x = u0 + s*du, y = v0 + t*dv，展开 z 的幂次系数 p[i][j]（s^i t^j）。
    const double p[3][3] = {
        {
            a * u0 * u0 + b * u0 * v0 + c * v0 * v0 + d * u0 + e * v0 + f,
            b * u0 * dv + 2.0 * c * v0 * dv + e * dv,
            c * dv * dv
        },
        {
            2.0 * a * u0 * du + b * v0 * du + d * du,
            b * du * dv,
            0.0
        },
        {
            a * du * du,
            0.0,
            0.0
        }
    };

    const gp_Vec axisU(patch.axisU[0], patch.axisU[1], patch.axisU[2]);
    const gp_Vec axisV(patch.axisV[0], patch.axisV[1], patch.axisV[2]);
    const gp_Vec axisN(patch.axisN[0], patch.axisN[1], patch.axisN[2]);
    const gp_Pnt origin(patch.origin[0], patch.origin[1], patch.origin[2]);

    TColgp_Array2OfPnt poles(1, 3, 1, 3);
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            double height = 0.0;
            for (int k = 0; k <= i; ++k)
            {
                for (int l = 0; l <= j; ++l)
                {
                    height += binomialRatio(i, k) * binomialRatio(j, l) * p[k][l];
                }
            }
            const double x = u0 + (static_cast<double>(i) / 2.0) * du;
            const double y = v0 + (static_cast<double>(j) / 2.0) * dv;
            gp_Pnt pole = origin;
            pole.Translate(axisU * x);
            pole.Translate(axisV * y);
            pole.Translate(axisN * height);
            poles.SetValue(i + 1, j + 1, pole);
        }
    }

    Handle(Geom_BezierSurface) surface = new Geom_BezierSurface(poles);
    BRepBuilderAPI_MakeFace maker(surface, 1.0e-6);
    if (!maker.IsDone())
    {
        errorMessage = "无法由二次曲面生成面";
        return false;
    }

    face = maker.Face();
    return !face.IsNull();
}
