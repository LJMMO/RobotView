#include "part/RobotOcctFacePicker.h"

#include <BRep_Tool.hxx>
#include <Geom_Surface.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

namespace
{
double distancePointToFace(const gp_Pnt& point, const TopoDS_Face& face)
{
    const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
    if (surface.IsNull())
    {
        return 1.0e20;
    }

    GeomAPI_ProjectPointOnSurf projector(point, surface);
    if (projector.NbPoints() <= 0)
    {
        return 1.0e20;
    }
    return projector.LowerDistance();
}
} // namespace

int RobotOcctFacePicker::faceCount(const TopoDS_Shape& shape)
{
    if (shape.IsNull())
    {
        return 0;
    }

    TopTools_IndexedMapOfShape faceMap;
    TopExp::MapShapes(shape, TopAbs_FACE, faceMap);
    return faceMap.Extent();
}

TopoDS_Face RobotOcctFacePicker::faceByIndex(const TopoDS_Shape& shape, int oneBasedIndex)
{
    if (shape.IsNull() || oneBasedIndex <= 0)
    {
        return TopoDS_Face();
    }

    TopTools_IndexedMapOfShape faceMap;
    TopExp::MapShapes(shape, TopAbs_FACE, faceMap);
    if (oneBasedIndex > faceMap.Extent())
    {
        return TopoDS_Face();
    }
    return TopoDS::Face(faceMap(oneBasedIndex));
}

int RobotOcctFacePicker::pickFaceNearPoint(
    const TopoDS_Shape& shape,
    const gp_Pnt& shapePoint,
    double maxDistance)
{
    if (shape.IsNull() || maxDistance <= 1.0e-9)
    {
        return -1;
    }

    TopTools_IndexedMapOfShape faceMap;
    TopExp::MapShapes(shape, TopAbs_FACE, faceMap);

    int bestIndex = -1;
    double bestDistance = maxDistance;
    for (int index = 1; index <= faceMap.Extent(); ++index)
    {
        const TopoDS_Face face = TopoDS::Face(faceMap(index));
        const double distance = distancePointToFace(shapePoint, face);
        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestIndex = index;
        }
    }
    return bestIndex;
}
