#include "part/RobotOcctFaceDiscretizer.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>

bool RobotOcctFaceDiscretizer::discretize(
    const TopoDS_Face& face,
    double stepLengthMm,
    std::vector<RobotOcctEdgeSample>& outSamples,
    std::string& errorMessage)
{
    outSamples.clear();
    if (face.IsNull())
    {
        errorMessage = "Face is null";
        return false;
    }

    const double step = stepLengthMm > 1.0e-6 ? stepLengthMm : 10.0;
    BRepAdaptor_Surface surface(face);
    const double uMin = surface.FirstUParameter();
    const double uMax = surface.LastUParameter();
    const double vMin = surface.FirstVParameter();
    const double vMax = surface.LastVParameter();

    const int uCount = std::max(2, static_cast<int>(std::ceil((uMax - uMin) / step)) + 1);
    const int vCount = std::max(2, static_cast<int>(std::ceil((vMax - vMin) / step)) + 1);

    auto appendSample = [&](double u, double v) {
        RobotOcctEdgeSample sample;
        gp_Pnt point;
        gp_Vec du;
        gp_Vec dv;
        surface.D1(u, v, point, du, dv);
        sample.point = point;
        gp_Vec normal = du ^ dv;
        if (normal.Magnitude() <= 1.0e-9)
        {
            sample.tangent = gp_Dir(1.0, 0.0, 0.0);
        }
        else
        {
            normal.Normalize();
            sample.tangent = gp_Dir(normal);
        }
        outSamples.push_back(sample);
    };

    for (int vIndex = 0; vIndex < vCount; ++vIndex)
    {
        const double v = vMin + (vMax - vMin) * static_cast<double>(vIndex) / static_cast<double>(vCount - 1);
        if (vIndex % 2 == 0)
        {
            for (int uIndex = 0; uIndex < uCount; ++uIndex)
            {
                const double u = uMin + (uMax - uMin) * static_cast<double>(uIndex) / static_cast<double>(uCount - 1);
                appendSample(u, v);
            }
        }
        else
        {
            for (int uIndex = uCount - 1; uIndex >= 0; --uIndex)
            {
                const double u = uMin + (uMax - uMin) * static_cast<double>(uIndex) / static_cast<double>(uCount - 1);
                appendSample(u, v);
            }
        }
    }

    if (outSamples.empty())
    {
        errorMessage = "Face discretization produced no samples";
        return false;
    }
    return true;
}
