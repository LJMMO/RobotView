#include "part/RobotOcctVertexPicker.h"

#include <BRep_Tool.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Vertex.hxx>

int RobotOcctVertexPicker::vertexCount(const TopoDS_Shape& shape)
{
    if (shape.IsNull())
    {
        return 0;
    }

    TopTools_IndexedMapOfShape vertexMap;
    TopExp::MapShapes(shape, TopAbs_VERTEX, vertexMap);
    return vertexMap.Extent();
}

gp_Pnt RobotOcctVertexPicker::vertexPointByIndex(const TopoDS_Shape& shape, int oneBasedIndex)
{
    if (shape.IsNull() || oneBasedIndex <= 0)
    {
        return gp_Pnt();
    }

    TopTools_IndexedMapOfShape vertexMap;
    TopExp::MapShapes(shape, TopAbs_VERTEX, vertexMap);
    if (oneBasedIndex > vertexMap.Extent())
    {
        return gp_Pnt();
    }

    const TopoDS_Vertex vertex = TopoDS::Vertex(vertexMap(oneBasedIndex));
    return BRep_Tool::Pnt(vertex);
}

int RobotOcctVertexPicker::pickVertexNearPoint(
    const TopoDS_Shape& shape,
    const gp_Pnt& shapePoint,
    double maxDistance)
{
    if (shape.IsNull() || maxDistance <= 1.0e-9)
    {
        return -1;
    }

    TopTools_IndexedMapOfShape vertexMap;
    TopExp::MapShapes(shape, TopAbs_VERTEX, vertexMap);

    int bestIndex = -1;
    double bestDistance = maxDistance;
    for (int index = 1; index <= vertexMap.Extent(); ++index)
    {
        const TopoDS_Vertex vertex = TopoDS::Vertex(vertexMap(index));
        const gp_Pnt point = BRep_Tool::Pnt(vertex);
        const double distance = shapePoint.Distance(point);
        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestIndex = index;
        }
    }
    return bestIndex;
}
