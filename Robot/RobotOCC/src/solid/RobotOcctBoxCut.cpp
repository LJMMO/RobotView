#include "solid/RobotOcctBoxCut.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <TopoDS_Shape.hxx>

bool RobotOcctBoxCut::apply(
    TopoDS_Shape& inOutShape,
    const gp_Pnt& center,
    const gp_Dir& axisIntoBody,
    double width,
    double depth,
    std::string& errorMessage)
{
    errorMessage.clear();

    if (inOutShape.IsNull())
    {
        errorMessage = "CAD 实体无效";
        return false;
    }

    if (width <= 1.0e-9 || depth <= 1.0e-9)
    {
        errorMessage = "盒形边长或深度无效";
        return false;
    }

    const gp_Ax2 axis(center, axisIntoBody);
    const gp_Dir xDir = axis.XDirection();
    const gp_Dir yDir = axis.YDirection();
    const gp_Vec halfWidthX = gp_Vec(xDir) * (width * 0.5);
    const gp_Vec halfWidthY = gp_Vec(yDir) * (width * 0.5);
    const gp_Vec depthVec = gp_Vec(axisIntoBody) * depth;

    const gp_Pnt cornerMin = center.Translated(-halfWidthX - halfWidthY);
    const gp_Pnt cornerMax = center.Translated(halfWidthX + halfWidthY + depthVec);

    BRepPrimAPI_MakeBox boxMaker(cornerMin, cornerMax);
    const TopoDS_Shape cutter = boxMaker.Shape();
    if (cutter.IsNull())
    {
        errorMessage = "无法创建盒形切除体";
        return false;
    }

    BRepAlgoAPI_Cut cutOperation(inOutShape, cutter);
    cutOperation.SetFuzzyValue(1.0e-6);
    cutOperation.Build();
    if (!cutOperation.IsDone())
    {
        errorMessage = "盒形布尔切除失败";
        return false;
    }

    const TopoDS_Shape result = cutOperation.Shape();
    if (result.IsNull())
    {
        errorMessage = "盒形切除结果为空";
        return false;
    }

    inOutShape = result;
    return true;
}
