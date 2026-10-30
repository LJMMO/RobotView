#include "io/RobotOcctModelExporter.h"

#include <StlAPI_Writer.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>
#include <TopoDS_Shape.hxx>

bool RobotOcctModelExporter::exportStep(
    const TopoDS_Shape& shape,
    const std::string& filePath,
    std::string& errorMessage)
{
    errorMessage.clear();
    if (shape.IsNull())
    {
        errorMessage = "CAD 实体无效";
        return false;
    }

    if (filePath.empty())
    {
        errorMessage = "导出路径无效";
        return false;
    }

    STEPControl_Writer writer;
    const IFSelect_ReturnStatus transferStatus = writer.Transfer(shape, STEPControl_AsIs);
    if (transferStatus != IFSelect_RetDone)
    {
        errorMessage = "STEP 转换失败";
        return false;
    }

    const IFSelect_ReturnStatus writeStatus = writer.Write(filePath.c_str());
    if (writeStatus != IFSelect_RetDone)
    {
        errorMessage = "STEP 写入失败";
        return false;
    }

    return true;
}

bool RobotOcctModelExporter::exportStl(
    const TopoDS_Shape& shape,
    const std::string& filePath,
    std::string& errorMessage)
{
    errorMessage.clear();
    if (shape.IsNull())
    {
        errorMessage = "CAD 实体无效";
        return false;
    }

    if (filePath.empty())
    {
        errorMessage = "导出路径无效";
        return false;
    }

    StlAPI_Writer writer;
    writer.ASCIIMode() = Standard_True;
    if (!writer.Write(shape, filePath.c_str()))
    {
        errorMessage = "STL 写入失败";
        return false;
    }

    return true;
}
