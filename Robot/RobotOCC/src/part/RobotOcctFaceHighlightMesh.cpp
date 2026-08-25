#include "part/RobotOcctFaceHighlightMesh.h"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>

bool RobotOcctFaceHighlightMesh::buildMesh(
    const TopoDS_Face& face,
    std::vector<gp_Pnt>& outVertices,
    std::vector<uint32_t>& outIndices)
{
    outVertices.clear();
    outIndices.clear();
    if (face.IsNull())
    {
        return false;
    }

    TopoDS_Face meshedFace = face;
    BRepMesh_IncrementalMesh mesher(meshedFace, 0.8, Standard_False, 0.5, Standard_True);

    TopLoc_Location location;
    const Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(meshedFace, location);
    if (triangulation.IsNull())
    {
        return false;
    }

    const gp_Trsf transform = location.Transformation();
    const Standard_Integer nodeCount = triangulation->NbNodes();
    outVertices.reserve(static_cast<size_t>(nodeCount));
    for (Standard_Integer nodeIndex = 1; nodeIndex <= nodeCount; ++nodeIndex)
    {
        outVertices.push_back(triangulation->Node(nodeIndex).Transformed(transform));
    }

    const Standard_Integer triangleCount = triangulation->NbTriangles();
    outIndices.reserve(static_cast<size_t>(triangleCount) * 3U);
    for (Standard_Integer triangleIndex = 1; triangleIndex <= triangleCount; ++triangleIndex)
    {
        Standard_Integer n1 = 0;
        Standard_Integer n2 = 0;
        Standard_Integer n3 = 0;
        triangulation->Triangle(triangleIndex).Get(n1, n2, n3);
        outIndices.push_back(static_cast<uint32_t>(n1 - 1));
        outIndices.push_back(static_cast<uint32_t>(n2 - 1));
        outIndices.push_back(static_cast<uint32_t>(n3 - 1));
    }

    return !outVertices.empty() && !outIndices.empty();
}
