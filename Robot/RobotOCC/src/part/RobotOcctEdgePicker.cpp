#include "part/RobotOcctEdgePicker.h"

#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

namespace
{
    double distancePointToEdge(const gp_Pnt& point, const TopoDS_Edge& edge)
    {
        Standard_Real first = 0.0;
        Standard_Real last = 0.0;
        const Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
        if (curve.IsNull())
        {
            return 1.0e20;
        }

        GeomAPI_ProjectPointOnCurve projector(point, curve, first, last);
        if (projector.NbPoints() <= 0)
        {
            return 1.0e20;
        }
        return projector.LowerDistance();
    }
}

int RobotOcctEdgePicker::edgeCount(const TopoDS_Shape& shape)
{
    if (shape.IsNull())
    {
        return 0;
    }

    TopTools_IndexedMapOfShape edgeMap;
    TopExp::MapShapes(shape, TopAbs_EDGE, edgeMap);
    return edgeMap.Extent();
}

TopoDS_Edge RobotOcctEdgePicker::edgeByIndex(const TopoDS_Shape& shape, int oneBasedIndex)
{
    if (shape.IsNull() || oneBasedIndex <= 0)
    {
        return TopoDS_Edge();
    }

    TopTools_IndexedMapOfShape edgeMap;
    TopExp::MapShapes(shape, TopAbs_EDGE, edgeMap);
    if (oneBasedIndex > edgeMap.Extent())
    {
        return TopoDS_Edge();
    }
    return TopoDS::Edge(edgeMap(oneBasedIndex));
}

int RobotOcctEdgePicker::pickEdgeNearPoint(
    const TopoDS_Shape& shape,
    const gp_Pnt& shapePoint,
    double maxDistance)
{
    if (shape.IsNull() || maxDistance <= 1.0e-9)
    {
        return -1;
    }

    TopTools_IndexedMapOfShape edgeMap;
    TopExp::MapShapes(shape, TopAbs_EDGE, edgeMap);

    int bestIndex = -1;
    double bestDistance = maxDistance;
    for (int index = 1; index <= edgeMap.Extent(); ++index)
    {
        const TopoDS_Edge edge = TopoDS::Edge(edgeMap(index));
        const double distance = distancePointToEdge(shapePoint, edge);
        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestIndex = index;
        }
    }
    return bestIndex;
}
