#ifndef _ROBOTOCC_SHAPE_SERIALIZER_H_
#define _ROBOTOCC_SHAPE_SERIALIZER_H_
#include "RobotExport.h"

#include "mesh/RobotOcctMeshData.h"

#include <string>

class TopoDS_Shape;

// 用 OCCT BinTools 把 TopoDS_Shape 与二进制字节流互转，供 .jun 工程包内嵌几何使用。
// 只有三角网格、没有精确 B-Rep 的模型（STL/OBJ 导入）先包成携带 Poly_Triangulation
// 的面，从而所有几何都走同一条 OCCT 序列化通道。
class ROBOTOCC_API RobotOcctShapeSerializer
{
public:
    static bool writeShape(const TopoDS_Shape& shape, std::string& outBytes, std::string& errorMessage);
    static bool readShape(const std::string& bytes, TopoDS_Shape& outShape, std::string& errorMessage);

    static bool shapeFromMesh(const RobotOcctMeshData& mesh, TopoDS_Shape& outShape, std::string& errorMessage);
    static bool meshFromShape(const TopoDS_Shape& shape, RobotOcctMeshData& mesh, std::string& errorMessage);

    static bool hasTriangulation(const TopoDS_Shape& shape);
    // 形状是否含有精确 B-Rep 面（区分真实 CAD 与纯三角面包装）。
    static bool hasExactGeometry(const TopoDS_Shape& shape);
};

#endif // _ROBOTOCC_SHAPE_SERIALIZER_H_
