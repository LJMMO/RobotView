#include "solid/RobotOcctCircularCut.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <TopoDS_Shape.hxx>

bool RobotOcctCircularCut::apply(
    TopoDS_Shape& inOutShape,
    const gp_Pnt& center,
    const gp_Dir& axisIntoBody,
    double radius,
    double depth,
    std::string& errorMessage)
{
    errorMessage.clear();

    if (inOutShape.IsNull())
    {
        errorMessage = "CAD 实体无效";
        return false;
    }

    if (radius <= 1.0e-9 || depth <= 1.0e-9)
    {
        errorMessage = "挖槽半径或深度无效";
        return false;
    }

    const gp_Ax2 axis(center, axisIntoBody);
    BRepPrimAPI_MakeCylinder cylinderMaker(axis, radius, depth);
    const TopoDS_Shape cutter = cylinderMaker.Shape();
    if (cutter.IsNull())
    {
        errorMessage = "无法创建挖槽圆柱体";
        return false;
    }

    BRepAlgoAPI_Cut cutOperation(inOutShape, cutter);
    cutOperation.SetFuzzyValue(1.0e-6);
    cutOperation.Build();
    if (!cutOperation.IsDone())
    {
        errorMessage = "布尔切除失败";
        return false;
    }

    const TopoDS_Shape result = cutOperation.Shape();
    if (result.IsNull())
    {
        errorMessage = "切除结果为空";
        return false;
    }

    inOutShape = result;
    return true;
}
