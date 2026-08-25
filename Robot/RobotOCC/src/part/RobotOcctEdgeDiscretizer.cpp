#include "part/RobotOcctEdgeDiscretizer.h"

#include <BRepAdaptor_CompCurve.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <TopoDS_Wire.hxx>

namespace
{
gp_Dir tangentAtParameter(const BRepAdaptor_Curve& curve, double parameter)
{
    gp_Pnt point;
    gp_Vec tangent;
    curve.D1(parameter, point, tangent);
    if (tangent.Magnitude() <= 1.0e-9)
    {
        return gp_Dir(1.0, 0.0, 0.0);
    }
    tangent.Normalize();
    return gp_Dir(tangent);
}
} // namespace

bool RobotOcctEdgeDiscretizer::discretize(
    const TopoDS_Edge& edge,
    double stepLength,
    std::vector<RobotOcctEdgeSample>& outSamples,
    std::string& errorMessage)
{
    outSamples.clear();
    if (edge.IsNull())
    {
        errorMessage = "Edge is null";
        return false;
    }

    const double step = stepLength > 1.0e-6 ? stepLength : 5.0;
    BRepAdaptor_Curve curve(edge);
    if (!curve.Is3DCurve())
    {
        errorMessage = "Edge has no 3D curve";
        return false;
    }

    GeomAdaptor_Curve adaptor(curve.Curve().Curve(), curve.FirstParameter(), curve.LastParameter());
    GCPnts_UniformAbscissa discretizer(adaptor, step);
    if (!discretizer.IsDone() || discretizer.NbPoints() <= 0)
    {
        errorMessage = "Uniform abscissa discretization failed";
        return false;
    }

    outSamples.reserve(static_cast<size_t>(discretizer.NbPoints()));
    for (int index = 1; index <= discretizer.NbPoints(); ++index)
    {
        const double parameter = discretizer.Parameter(index);
        RobotOcctEdgeSample sample;
        sample.point = curve.Value(parameter);
        sample.tangent = tangentAtParameter(curve, parameter);
        outSamples.push_back(sample);
    }
    return !outSamples.empty();
}

bool RobotOcctEdgeDiscretizer::discretizeWire(
    const TopoDS_Wire& wire,
    double stepLength,
    std::vector<RobotOcctEdgeSample>& outSamples,
    std::string& errorMessage)
{
    outSamples.clear();
    if (wire.IsNull())
    {
        errorMessage = "Wire is null";
        return false;
    }

    const double step = stepLength > 1.0e-6 ? stepLength : 5.0;
    BRepAdaptor_CompCurve compCurve(wire);
    GCPnts_UniformAbscissa discretizer(compCurve, step);
    if (!discretizer.IsDone() || discretizer.NbPoints() <= 0)
    {
        errorMessage = "Wire uniform abscissa discretization failed";
        return false;
    }

    outSamples.reserve(static_cast<size_t>(discretizer.NbPoints()));
    for (int index = 1; index <= discretizer.NbPoints(); ++index)
    {
        const double parameter = discretizer.Parameter(index);
        RobotOcctEdgeSample sample;
        sample.point = compCurve.Value(parameter);
        gp_Pnt point;
        gp_Vec tangent;
        compCurve.D1(parameter, point, tangent);
        if (tangent.Magnitude() <= 1.0e-9)
        {
            sample.tangent = gp_Dir(1.0, 0.0, 0.0);
        }
        else
        {
            tangent.Normalize();
            sample.tangent = gp_Dir(tangent);
        }
        outSamples.push_back(sample);
    }
    return !outSamples.empty();
}
