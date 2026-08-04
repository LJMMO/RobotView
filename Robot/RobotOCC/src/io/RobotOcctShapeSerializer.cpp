#include "io/RobotOcctShapeSerializer.h"

#include "io/RobotOcctModelImporter.h"

#include <sstream>

#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BinTools.hxx>
#include <BinTools_FormatVersion.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec3f.hxx>

bool RobotOcctShapeSerializer::writeShape(
    const TopoDS_Shape& shape,
    std::string& outBytes,
    std::string& errorMessage)
{
    outBytes.clear();
    errorMessage.clear();

    if (shape.IsNull())
    {
        errorMessage = "CAD 实体为空，无法序列化";
        return false;
    }

    try
    {
        std::ostringstream stream(std::ios::out | std::ios::binary);
        BinTools::Write(shape, stream, Standard_True, Standard_True, BinTools_FormatVersion_CURRENT);
        outBytes = stream.str();
    }
    catch (const Standard_Failure& failure)
    {
        errorMessage = std::string("BRep 序列化失败: ") + failure.GetMessageString();
        return false;
    }

    if (outBytes.empty())
    {
        errorMessage = "BRep 序列化结果为空";
        return false;
    }
    return true;
}

bool RobotOcctShapeSerializer::readShape(
    const std::string& bytes,
    TopoDS_Shape& outShape,
    std::string& errorMessage)
{
    outShape.Nullify();
    errorMessage.clear();

    if (bytes.empty())
    {
        errorMessage = "BRep 数据为空";
        return false;
    }

    try
    {
        std::istringstream stream(bytes, std::ios::in | std::ios::binary);
        BinTools::Read(outShape, stream);
    }
    catch (const Standard_Failure& failure)
    {
        errorMessage = std::string("BRep 反序列化失败: ") + failure.GetMessageString();
        outShape.Nullify();
        return false;
    }

    if (outShape.IsNull())
    {
        errorMessage = "BRep 反序列化得到空实体";
        return false;
    }
    return true;
}

bool RobotOcctShapeSerializer::shapeFromMesh(
    const RobotOcctMeshData& mesh,
    TopoDS_Shape& outShape,
    std::string& errorMessage)
{
    outShape.Nullify();
    errorMessage.clear();

    if (mesh.empty() || mesh.vertices.size() % 3 != 0 || mesh.indices.size() % 3 != 0)
    {
        errorMessage = "三角网格数据无效";
        return false;
    }

    const Standard_Integer nodeCount = static_cast<Standard_Integer>(mesh.vertices.size() / 3);
    const Standard_Integer triangleCount = static_cast<Standard_Integer>(mesh.indices.size() / 3);
    const bool hasNormals = mesh.normals.size() == mesh.vertices.size();

    try
    {
        Handle(Poly_Triangulation) triangulation =
            new Poly_Triangulation(nodeCount, triangleCount, Standard_False, hasNormals);

        for (Standard_Integer index = 0; index < nodeCount; ++index)
        {
            const size_t offset = static_cast<size_t>(index) * 3U;
            triangulation->SetNode(
                index + 1,
                gp_Pnt(mesh.vertices[offset], mesh.vertices[offset + 1], mesh.vertices[offset + 2]));
            if (hasNormals)
            {
                triangulation->SetNormal(
                    index + 1,
                    gp_Vec3f(mesh.normals[offset], mesh.normals[offset + 1], mesh.normals[offset + 2]));
            }
        }

        for (Standard_Integer index = 0; index < triangleCount; ++index)
        {
            const size_t offset = static_cast<size_t>(index) * 3U;
            const uint32_t n1 = mesh.indices[offset];
            const uint32_t n2 = mesh.indices[offset + 1];
            const uint32_t n3 = mesh.indices[offset + 2];
            if (static_cast<Standard_Integer>(n1) >= nodeCount
                || static_cast<Standard_Integer>(n2) >= nodeCount
                || static_cast<Standard_Integer>(n3) >= nodeCount)
            {
                errorMessage = "三角网格索引越界";
                return false;
            }
            triangulation->SetTriangle(
                index + 1,
                Poly_Triangle(
                    static_cast<Standard_Integer>(n1) + 1,
                    static_cast<Standard_Integer>(n2) + 1,
                    static_cast<Standard_Integer>(n3) + 1));
        }

        TopoDS_Face face;
        BRep_Builder builder;
        builder.MakeFace(face, triangulation);
        outShape = face;
    }
    catch (const Standard_Failure& failure)
    {
        errorMessage = std::string("三角网格转 BRep 失败: ") + failure.GetMessageString();
        outShape.Nullify();
        return false;
    }

    return !outShape.IsNull();
}

bool RobotOcctShapeSerializer::meshFromShape(
    const TopoDS_Shape& shape,
    RobotOcctMeshData& mesh,
    std::string& errorMessage)
{
    mesh.clear();
    errorMessage.clear();

    if (shape.IsNull())
    {
        errorMessage = "CAD 实体无效";
        return false;
    }

    if (hasTriangulation(shape)
        && RobotOcctModelImporter::extractTriangulation(shape, mesh, errorMessage))
    {
        return true;
    }

    return RobotOcctModelImporter::tessellateShape(shape, mesh, errorMessage);
}

bool RobotOcctShapeSerializer::hasTriangulation(const TopoDS_Shape& shape)
{
    if (shape.IsNull())
    {
        return false;
    }

    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next())
    {
        TopLoc_Location location;
        const Handle(Poly_Triangulation) triangulation =
            BRep_Tool::Triangulation(TopoDS::Face(explorer.Current()), location);
        if (!triangulation.IsNull() && triangulation->NbTriangles() > 0)
        {
            return true;
        }
    }
    return false;
}

bool RobotOcctShapeSerializer::hasExactGeometry(const TopoDS_Shape& shape)
{
    if (shape.IsNull())
    {
        return false;
    }

    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next())
    {
        TopLoc_Location location;
        if (!BRep_Tool::Surface(TopoDS::Face(explorer.Current()), location).IsNull())
        {
            return true;
        }
    }
    return false;
}
