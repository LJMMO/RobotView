#include "io/RobotOcctModelImporter.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#endif

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRep_Builder.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <IGESControl_Reader.hxx>
#include <Poly_Triangulation.hxx>
#include <RWStl.hxx>
#include <STEPControl_Reader.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>

namespace
{
    // Qt 传入的路径是 UTF-8。MSVC 的 filesystem::path(std::string) 与 OCCT 窄字符接口按系统 ANSI 码页解释，中文路径会直接失败。
    std::filesystem::path pathFromUtf8(const std::string& utf8Path)
    {
        if (utf8Path.empty())
        {
            return {};
        }
#ifdef _WIN32
        const int wideCount = MultiByteToWideChar(
            CP_UTF8,
            0,
            utf8Path.data(),
            static_cast<int>(utf8Path.size()),
            nullptr,
            0);
        if (wideCount <= 0)
        {
            return std::filesystem::path(utf8Path);
        }
        std::wstring wide(static_cast<size_t>(wideCount), L'\0');
        MultiByteToWideChar(
            CP_UTF8,
            0,
            utf8Path.data(),
            static_cast<int>(utf8Path.size()),
            wide.data(),
            wideCount);
        return std::filesystem::path(wide);
#else
        return std::filesystem::u8path(utf8Path);
#endif
    }

    std::string toLowerExt(const std::filesystem::path& path)
    {
        const std::wstring wideExt = path.extension().wstring();
        std::string ext;
        ext.reserve(wideExt.size());
        for (const wchar_t ch : wideExt)
        {
            if (ch < 128)
            {
                ext.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
            }
        }
        return ext;
    }

    // OCCT 7.9 的 ReadFile(char*) 在 Windows 上把窄字符串当作 UTF-8，再转成 UTF-16 打开文件。
    // 这里必须传入 Qt 给出的原始 UTF-8 路径，不能再转成系统 ANSI。
    std::string utf8PathForOcct(const std::string& utf8Path)
    {
        return utf8Path;
    }

    std::ifstream openTextFile(const std::filesystem::path& path)
    {
#ifdef _WIN32
        return std::ifstream(path.wstring());
#else
        return std::ifstream(path);
#endif
    }

    bool readStep(const std::string& filePath, TopoDS_Shape& shape, std::string& errorMessage)
    {
        STEPControl_Reader reader;
        const IFSelect_ReturnStatus status = reader.ReadFile(filePath.c_str());
        if (status != IFSelect_RetDone)
        {
            errorMessage = "STEP 文件读取失败";
            return false;
        }

        reader.TransferRoots();
        shape = reader.OneShape();
        if (shape.IsNull())
        {
            errorMessage = "STEP 文件未包含有效几何体";
            return false;
        }
        return true;
    }

    bool readIges(const std::string& filePath, TopoDS_Shape& shape, std::string& errorMessage)
    {
        IGESControl_Reader reader;
        const IFSelect_ReturnStatus status = reader.ReadFile(filePath.c_str());
        if (status != IFSelect_RetDone)
        {
            errorMessage = "IGES 文件读取失败";
            return false;
        }

        reader.TransferRoots();
        shape = reader.OneShape();
        if (shape.IsNull())
        {
            errorMessage = "IGES 文件未包含有效几何体";
            return false;
        }
        return true;
    }

    bool readBrep(const std::string& filePath, TopoDS_Shape& shape, std::string& errorMessage)
    {
        BRep_Builder builder;
        if (!BRepTools::Read(shape, filePath.c_str(), builder) || shape.IsNull())
        {
            errorMessage = "BREP 文件读取失败";
            return false;
        }
        return true;
    }

    bool triangulationToMesh(
        const Handle(Poly_Triangulation)& triangulation,
        RobotOcctMeshData& mesh,
        std::string& errorMessage,
        const gp_Trsf* transform = nullptr)
    {
        if (triangulation.IsNull())
        {
            errorMessage = "三角网格为空";
            return false;
        }

        const Standard_Integer vertexOffset = static_cast<Standard_Integer>(mesh.vertices.size() / 3);
        const Standard_Integer nodeCount = triangulation->NbNodes();

        mesh.vertices.reserve(mesh.vertices.size() + static_cast<size_t>(nodeCount) * 3U);
        for (Standard_Integer nodeIndex = 1; nodeIndex <= nodeCount; ++nodeIndex)
        {
            gp_Pnt point = triangulation->Node(nodeIndex);
            if (transform)
            {
                point.Transform(*transform);
            }

            mesh.vertices.push_back(static_cast<float>(point.X()));
            mesh.vertices.push_back(static_cast<float>(point.Y()));
            mesh.vertices.push_back(static_cast<float>(point.Z()));
        }

        const Standard_Integer triangleCount = triangulation->NbTriangles();
        mesh.indices.reserve(mesh.indices.size() + static_cast<size_t>(triangleCount) * 3U);
        for (Standard_Integer triangleIndex = 1; triangleIndex <= triangleCount; ++triangleIndex)
        {
            Standard_Integer n1 = 0;
            Standard_Integer n2 = 0;
            Standard_Integer n3 = 0;
            triangulation->Triangle(triangleIndex).Get(n1, n2, n3);

            mesh.indices.push_back(static_cast<uint32_t>(vertexOffset + n1 - 1));
            mesh.indices.push_back(static_cast<uint32_t>(vertexOffset + n2 - 1));
            mesh.indices.push_back(static_cast<uint32_t>(vertexOffset + n3 - 1));
        }

        if (mesh.empty())
        {
            errorMessage = "三角网格未包含有效数据";
            return false;
        }

        return true;
    }

    bool readStl(const std::string& filePath, RobotOcctMeshData& mesh, std::string& errorMessage)
    {
        const Handle(Poly_Triangulation) triangulation = RWStl::ReadFile(filePath.c_str());
        if (triangulation.IsNull())
        {
            errorMessage = "STL 文件读取失败";
            return false;
        }
        return triangulationToMesh(triangulation, mesh, errorMessage);
    }

    int parseObjIndexToken(const std::string& token, int vertexCount)
    {
        if (token.empty())
        {
            return 0;
        }

        const size_t slashIndex = token.find('/');
        const std::string indexText = slashIndex == std::string::npos
            ? token
            : token.substr(0, slashIndex);

        int index = std::stoi(indexText);
        if (index < 0)
        {
            index = vertexCount + index + 1;
        }
        return index;
    }

    bool readObj(const std::filesystem::path& filePath, RobotOcctMeshData& mesh, std::string& errorMessage)
    {
        std::ifstream input = openTextFile(filePath);
        if (!input.is_open())
        {
            errorMessage = "OBJ 文件打开失败";
            return false;
        }

        std::vector<float> positions;
        std::vector<uint32_t> indices;
        std::string line;
        while (std::getline(input, line))
        {
            if (line.empty() || line[0] == '#')
            {
                continue;
            }

            std::istringstream stream(line);
            std::string token;
            stream >> token;
            if (token == "v")
            {
                float x = 0.0f;
                float y = 0.0f;
                float z = 0.0f;
                stream >> x >> y >> z;
                positions.push_back(x);
                positions.push_back(y);
                positions.push_back(z);
            }
            else if (token == "f")
            {
                std::vector<uint32_t> faceVertices;
                std::string vertexToken;
                while (stream >> vertexToken)
                {
                    const int vertexIndex = parseObjIndexToken(vertexToken, static_cast<int>(positions.size() / 3));
                    if (vertexIndex <= 0)
                    {
                        continue;
                    }
                    faceVertices.push_back(static_cast<uint32_t>(vertexIndex - 1));
                }

                if (faceVertices.size() < 3)
                {
                    continue;
                }

                for (size_t triangleStart = 1; triangleStart + 1 < faceVertices.size(); ++triangleStart)
                {
                    indices.push_back(faceVertices[0]);
                    indices.push_back(faceVertices[triangleStart]);
                    indices.push_back(faceVertices[triangleStart + 1]);
                }
            }
        }

        if (positions.empty() || indices.empty())
        {
            errorMessage = "OBJ 未包含有效三角网格";
            return false;
        }

        mesh.vertices = std::move(positions);
        mesh.indices = std::move(indices);
        return true;
    }

    bool readShape(
        const std::string& utf8Path,
        const std::string& ext,
        TopoDS_Shape& shape,
        std::string& errorMessage)
    {
        if (ext == ".step" || ext == ".stp")
        {
            return readStep(utf8Path, shape, errorMessage);
        }
        if (ext == ".iges" || ext == ".igs")
        {
            return readIges(utf8Path, shape, errorMessage);
        }
        if (ext == ".brep")
        {
            return readBrep(utf8Path, shape, errorMessage);
        }

        errorMessage = "不支持的 CAD 格式: " + ext;
        return false;
    }

    void appendFaceMesh(
        const TopoDS_Face& face,
        RobotOcctMeshData& mesh)
    {
        TopLoc_Location location;
        Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(face, location);
        if (triangulation.IsNull())
        {
            return;
        }

        const gp_Trsf transform = location.Transformation();
        const Standard_Integer vertexOffset = static_cast<Standard_Integer>(mesh.vertices.size() / 3);
        const Standard_Integer nodeCount = triangulation->NbNodes();

        mesh.vertices.reserve(mesh.vertices.size() + static_cast<size_t>(nodeCount) * 3U);
        for (Standard_Integer nodeIndex = 1; nodeIndex <= nodeCount; ++nodeIndex)
        {
            const gp_Pnt point = triangulation->Node(nodeIndex).Transformed(transform);
            mesh.vertices.push_back(static_cast<float>(point.X()));
            mesh.vertices.push_back(static_cast<float>(point.Y()));
            mesh.vertices.push_back(static_cast<float>(point.Z()));
        }

        const Standard_Integer triangleCount = triangulation->NbTriangles();
        mesh.indices.reserve(mesh.indices.size() + static_cast<size_t>(triangleCount) * 3U);
        for (Standard_Integer triangleIndex = 1; triangleIndex <= triangleCount; ++triangleIndex)
        {
            Standard_Integer n1 = 0;
            Standard_Integer n2 = 0;
            Standard_Integer n3 = 0;
            triangulation->Triangle(triangleIndex).Get(n1, n2, n3);

            mesh.indices.push_back(static_cast<uint32_t>(vertexOffset + n1 - 1));
            mesh.indices.push_back(static_cast<uint32_t>(vertexOffset + n2 - 1));
            mesh.indices.push_back(static_cast<uint32_t>(vertexOffset + n3 - 1));
        }
    }

    // Per-triangle outward fix: works for cubes even when half the triangles are inward (3 vs 3).
    void fixOutwardTriangleWinding(RobotOcctMeshData& mesh)
    {
        if (mesh.vertices.size() < 9 || mesh.indices.size() < 3)
        {
            return;
        }

        double centerX = 0.0;
        double centerY = 0.0;
        double centerZ = 0.0;
        const size_t vertexCount = mesh.vertices.size() / 3;
        for (size_t index = 0; index + 2 < mesh.vertices.size(); index += 3)
        {
            centerX += mesh.vertices[index];
            centerY += mesh.vertices[index + 1];
            centerZ += mesh.vertices[index + 2];
        }
        centerX /= static_cast<double>(vertexCount);
        centerY /= static_cast<double>(vertexCount);
        centerZ /= static_cast<double>(vertexCount);

        for (size_t index = 0; index + 2 < mesh.indices.size(); index += 3)
        {
            const uint32_t i0 = mesh.indices[index];
            const uint32_t i1 = mesh.indices[index + 1];
            const uint32_t i2 = mesh.indices[index + 2];

            const float* v0 = &mesh.vertices[i0 * 3];
            const float* v1 = &mesh.vertices[i1 * 3];
            const float* v2 = &mesh.vertices[i2 * 3];

            const float ax = v1[0] - v0[0];
            const float ay = v1[1] - v0[1];
            const float az = v1[2] - v0[2];
            const float bx = v2[0] - v0[0];
            const float by = v2[1] - v0[1];
            const float bz = v2[2] - v0[2];

            const float nx = ay * bz - az * by;
            const float ny = az * bx - ax * bz;
            const float nz = ax * by - ay * bx;

            const float cx = (v0[0] + v1[0] + v2[0]) / 3.0f - static_cast<float>(centerX);
            const float cy = (v0[1] + v1[1] + v2[1]) / 3.0f - static_cast<float>(centerY);
            const float cz = (v0[2] + v1[2] + v2[2]) / 3.0f - static_cast<float>(centerZ);
            if (nx * cx + ny * cy + nz * cz < 0.0f)
            {
                std::swap(mesh.indices[index + 1], mesh.indices[index + 2]);
            }
        }
    }

    void computeVertexNormals(RobotOcctMeshData& mesh)
    {
        mesh.normals.assign(mesh.vertices.size(), 0.0f);

        for (size_t index = 0; index + 2 < mesh.indices.size(); index += 3)
        {
            const uint32_t i0 = mesh.indices[index];
            const uint32_t i1 = mesh.indices[index + 1];
            const uint32_t i2 = mesh.indices[index + 2];

            const float* v0 = &mesh.vertices[i0 * 3];
            const float* v1 = &mesh.vertices[i1 * 3];
            const float* v2 = &mesh.vertices[i2 * 3];

            const float ax = v1[0] - v0[0];
            const float ay = v1[1] - v0[1];
            const float az = v1[2] - v0[2];
            const float bx = v2[0] - v0[0];
            const float by = v2[1] - v0[1];
            const float bz = v2[2] - v0[2];

            const float nx = ay * bz - az * by;
            const float ny = az * bx - ax * bz;
            const float nz = ax * by - ay * bx;

            for (const uint32_t vertexIndex : {i0, i1, i2})
            {
                float* normal = &mesh.normals[vertexIndex * 3];
                normal[0] += nx;
                normal[1] += ny;
                normal[2] += nz;
            }
        }

        for (size_t index = 0; index < mesh.normals.size(); index += 3)
        {
            float* normal = &mesh.normals[index];
            const float length = std::sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
            if (length > 1.0e-8f)
            {
                normal[0] /= length;
                normal[1] /= length;
                normal[2] /= length;
            }
            else
            {
                normal[0] = 0.0f;
                normal[1] = 0.0f;
                normal[2] = 1.0f;
            }
        }
    }

    bool shapeToMesh(const TopoDS_Shape& shape, RobotOcctMeshData& mesh, std::string& errorMessage)
    {
        double linearDeflection = 0.5;
        Bnd_Box bounds;
        BRepBndLib::Add(shape, bounds);
        if (!bounds.IsVoid())
        {
            double xmin = 0.0;
            double ymin = 0.0;
            double zmin = 0.0;
            double xmax = 0.0;
            double ymax = 0.0;
            double zmax = 0.0;
            bounds.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            const double dx = xmax - xmin;
            const double dy = ymax - ymin;
            const double dz = zmax - zmin;
            const double diagonal = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (std::isfinite(diagonal) && diagonal > 0.0)
            {
                linearDeflection = std::clamp(diagonal / 400.0, 0.5, 8.0);
            }
        }
        BRepMesh_IncrementalMesh mesher(shape, linearDeflection, Standard_False, 0.5, Standard_True);
        if (!mesher.IsDone())
        {
            errorMessage = "CAD 模型三角化失败";
            return false;
        }

        for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next())
        {
            appendFaceMesh(TopoDS::Face(explorer.Current()), mesh);
        }

        if (mesh.empty())
        {
            errorMessage = "CAD 模型未生成可显示网格";
            return false;
        }

        fixOutwardTriangleWinding(mesh);
        computeVertexNormals(mesh);
        return true;
    }
}

bool RobotOcctModelImporter::importFile(
    const std::string& filePath,
    RobotOcctMeshData& mesh,
    std::string& errorMessage)
{
    TopoDS_Shape shape;
    bool hasBrepSolid = false;
    return importCadWithSolid(filePath, mesh, shape, hasBrepSolid, errorMessage);
}

bool RobotOcctModelImporter::importCadWithSolid(
    const std::string& filePath,
    RobotOcctMeshData& mesh,
    TopoDS_Shape& outShape,
    bool& hasBrepSolid,
    std::string& errorMessage)
{
    mesh.clear();
    outShape.Nullify();
    hasBrepSolid = false;
    errorMessage.clear();

    const std::filesystem::path path = pathFromUtf8(filePath);
    if (filePath.empty() || !std::filesystem::exists(path))
    {
        errorMessage = "文件不存在";
        return false;
    }

    const std::string ext = toLowerExt(path);
    const std::string occtPath = utf8PathForOcct(filePath);
    if (ext == ".stl")
    {
        if (!readStl(occtPath, mesh, errorMessage))
        {
            return false;
        }
        fixOutwardTriangleWinding(mesh);
        computeVertexNormals(mesh);
        return true;
    }
    if (ext == ".obj")
    {
        if (!readObj(path, mesh, errorMessage))
        {
            return false;
        }
        fixOutwardTriangleWinding(mesh);
        computeVertexNormals(mesh);
        return true;
    }

    TopoDS_Shape shape;
    if (!readShape(occtPath, ext, shape, errorMessage))
    {
        return false;
    }

    if (!shapeToMesh(shape, mesh, errorMessage))
    {
        return false;
    }

    outShape = shape;
    hasBrepSolid = !outShape.IsNull();
    return true;
}

bool RobotOcctModelImporter::tessellateShape(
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

    return shapeToMesh(shape, mesh, errorMessage);
}

bool RobotOcctModelImporter::extractTriangulation(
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

    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next())
    {
        appendFaceMesh(TopoDS::Face(explorer.Current()), mesh);
    }

    if (mesh.empty())
    {
        errorMessage = "CAD 实体没有可用的三角化数据";
        return false;
    }

    fixOutwardTriangleWinding(mesh);
    computeVertexNormals(mesh);
    return true;
}

std::string RobotOcctModelImporter::supportedFormatsFilter()
{
    return "CAD 模型 (*.step *.stp *.iges *.igs *.brep *.stl *.obj);;STEP (*.step *.stp);;IGES (*.iges *.igs);;BREP (*.brep);;STL (*.stl);;Wavefront OBJ (*.obj);;所有文件 (*.*)";
}
