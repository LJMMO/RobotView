#include "solid/RobotOcctCircularFill.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <TopoDS_Shape.hxx>

bool RobotOcctCircularFill::apply(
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
        errorMessage = "填充半径或深度无效";
        return false;
    }

    const gp_Ax2 axis(center, axisIntoBody);
    BRepPrimAPI_MakeCylinder cylinderMaker(axis, radius, depth);
    const TopoDS_Shape filler = cylinderMaker.Shape();
    if (filler.IsNull())
    {
        errorMessage = "无法创建填充圆柱体";
        return false;
    }

    BRepAlgoAPI_Fuse fuseOperation(inOutShape, filler);
    fuseOperation.SetFuzzyValue(1.0e-6);
    fuseOperation.Build();
    if (!fuseOperation.IsDone())
    {
        errorMessage = "布尔填充失败";
        return false;
    }

    const TopoDS_Shape result = fuseOperation.Shape();
    if (result.IsNull())
    {
        errorMessage = "填充结果为空";
        return false;
    }

    inOutShape = result;
    return true;
}
