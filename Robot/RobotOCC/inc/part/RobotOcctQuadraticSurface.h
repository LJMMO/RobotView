#ifndef _ROBOTOCC_QUADRATIC_SURFACE_H_
#define _ROBOTOCC_QUADRATIC_SURFACE_H_
#include "RobotExport.h"

#include <array>
#include <string>

class TopoDS_Face;

struct ROBOTOCC_API RobotOcctQuadraticPatch
{
    std::array<double, 3> origin{};
    std::array<double, 3> axisU{};
    std::array<double, 3> axisV{};
    std::array<double, 3> axisN{};
    /// z = a x^2 + b xy + c y^2 + d x + e y + f，坐标为局部 (u, v)。
    std::array<double, 6> coefficients{};
    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;
};

class ROBOTOCC_API RobotOcctQuadraticSurface
{
public:
    static bool buildFace(
        const RobotOcctQuadraticPatch& patch,
        TopoDS_Face& face,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_QUADRATIC_SURFACE_H_
