#include "part/RobotOcctGeodesicFaceDiscretizer.h"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_Surface.hxx>
#include <Poly_Triangulation.hxx>
#include <TopLoc_Location.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <tuple>
#include <utility>
#include <vector>

namespace
{
struct MeshEdge
{
    int neighbor = -1;
    double length = 0.0;
};

struct QueueItem
{
    double distance = 0.0;
    int vertex = -1;
};

struct QueueCompare
{
    bool operator()(const QueueItem& left, const QueueItem& right) const
    {
        return left.distance > right.distance;
    }
};

std::vector<std::vector<int>> orderIsolineChains(const std::vector<std::pair<int, int>>& segments, int pointCount);

std::vector<gp_Pnt> resamplePolyline(const std::vector<gp_Pnt>& points, double step)
{
    if (points.size() < 2 || step <= 1.0e-6)
    {
        return points;
    }

    std::vector<gp_Pnt> sampled;
    sampled.push_back(points.front());
    double carried = 0.0;
    for (size_t index = 1; index < points.size(); ++index)
    {
        gp_Pnt from = points[index - 1];
        double remain = from.Distance(points[index]);
        if (remain < 1.0e-9)
        {
            continue;
        }
        gp_XYZ direction = points[index].XYZ() - from.XYZ();
        direction.Normalize();
        while (carried + remain >= step)
        {
            const double advance = step - carried;
            from = gp_Pnt(from.XYZ() + direction * advance);
            sampled.push_back(from);
            remain -= advance;
            carried = 0.0;
        }
        carried += remain;
    }
    if (sampled.back().Distance(points.back()) > step * 0.25)
    {
        sampled.push_back(points.back());
    }
    return sampled;
}

void markLongestBoundarySource(
    const std::vector<gp_Pnt>& nodes,
    const std::vector<std::array<int, 3>>& triangles,
    std::vector<char>& isSource)
{
    std::map<std::pair<int, int>, int> edgeUse;
    auto countEdge = [&](int first, int second) {
        if (first > second)
        {
            std::swap(first, second);
        }
        ++edgeUse[std::make_pair(first, second)];
    };
    for (const std::array<int, 3>& triangle : triangles)
    {
        countEdge(triangle[0], triangle[1]);
        countEdge(triangle[1], triangle[2]);
        countEdge(triangle[2], triangle[0]);
    }

    std::vector<std::vector<int>> boundaryNeighbors(nodes.size());
    for (const auto& edge : edgeUse)
    {
        if (edge.second != 1)
        {
            continue;
        }
        boundaryNeighbors[static_cast<size_t>(edge.first.first)].push_back(edge.first.second);
        boundaryNeighbors[static_cast<size_t>(edge.first.second)].push_back(edge.first.first);
    }

    const std::vector<std::vector<int>> chains = orderIsolineChains(
        [&]() {
            std::vector<std::pair<int, int>> segments;
            for (const auto& edge : edgeUse)
            {
                if (edge.second == 1)
                {
                    segments.emplace_back(edge.first.first, edge.first.second);
                }
            }
            return segments;
        }(),
        static_cast<int>(nodes.size()));

    auto lengthOf = [&](const std::vector<int>& vertices) {
        double length = 0.0;
        for (size_t index = 1; index < vertices.size(); ++index)
        {
            length += nodes[static_cast<size_t>(vertices[index - 1])].Distance(
                nodes[static_cast<size_t>(vertices[index])]);
        }
        return length;
    };

    std::vector<int> bestSide;
    double bestLength = -1.0;
    for (const std::vector<int>& chain : chains)
    {
        if (chain.size() < 2)
        {
            continue;
        }
        std::vector<int> corners;
        for (size_t index = 0; index < chain.size(); ++index)
        {
            const int previous = chain[(index + chain.size() - 1) % chain.size()];
            const int current = chain[index];
            const int next = chain[(index + 1) % chain.size()];
            if (boundaryNeighbors[static_cast<size_t>(current)].size() < 2)
            {
                corners.push_back(static_cast<int>(index));
                continue;
            }
            gp_Vec incoming(nodes[static_cast<size_t>(previous)], nodes[static_cast<size_t>(current)]);
            gp_Vec outgoing(nodes[static_cast<size_t>(current)], nodes[static_cast<size_t>(next)]);
            if (incoming.Magnitude() < 1.0e-9 || outgoing.Magnitude() < 1.0e-9)
            {
                continue;
            }
            incoming.Normalize();
            outgoing.Normalize();
            if (incoming.Dot(outgoing) < 0.3)
            {
                corners.push_back(static_cast<int>(index));
            }
        }

        if (corners.size() < 2)
        {
            const double length = lengthOf(chain);
            if (length > bestLength)
            {
                bestLength = length;
                bestSide = chain;
            }
            continue;
        }

        for (size_t cornerIndex = 0; cornerIndex < corners.size(); ++cornerIndex)
        {
            const int begin = corners[cornerIndex];
            const int end = corners[(cornerIndex + 1) % corners.size()];
            std::vector<int> side;
            for (int index = begin; index != end; index = (index + 1) % static_cast<int>(chain.size()))
            {
                side.push_back(chain[static_cast<size_t>(index)]);
            }
            side.push_back(chain[static_cast<size_t>(end)]);
            const double length = lengthOf(side);
            if (length > bestLength)
            {
                bestLength = length;
                bestSide = std::move(side);
            }
        }
    }

    for (int vertex : bestSide)
    {
        if (vertex >= 0 && vertex < static_cast<int>(isSource.size()))
        {
            isSource[static_cast<size_t>(vertex)] = 1;
        }
    }
}

gp_Pnt interpolatePoint(const gp_Pnt& from, const gp_Pnt& to, double fromDistance, double toDistance, double level)
{
    const double span = toDistance - fromDistance;
    const double ratio = std::abs(span) < 1.0e-12 ? 0.0 : (level - fromDistance) / span;
    const double clamped = std::max(0.0, std::min(1.0, ratio));
    return gp_Pnt(from.XYZ() * (1.0 - clamped) + to.XYZ() * clamped);
}

bool crossesLevel(double left, double right, double level)
{
    return (left < level && right > level) || (left > level && right < level);
}

std::vector<std::vector<int>> orderIsolineChains(const std::vector<std::pair<int, int>>& segments, int pointCount)
{
    std::vector<std::vector<int>> neighbors(static_cast<size_t>(pointCount));
    for (const std::pair<int, int>& segment : segments)
    {
        neighbors[static_cast<size_t>(segment.first)].push_back(segment.second);
        neighbors[static_cast<size_t>(segment.second)].push_back(segment.first);
    }

    std::vector<char> used(static_cast<size_t>(pointCount), 0);
    auto walk = [&](int start) {
        std::vector<int> chain;
        int previous = -1;
        int current = start;
        while (current >= 0 && !used[static_cast<size_t>(current)])
        {
            used[static_cast<size_t>(current)] = 1;
            chain.push_back(current);
            int next = -1;
            for (int neighbor : neighbors[static_cast<size_t>(current)])
            {
                if (neighbor != previous && !used[static_cast<size_t>(neighbor)])
                {
                    next = neighbor;
                    break;
                }
            }
            previous = current;
            current = next;
        }
        return chain;
    };

    std::vector<std::vector<int>> chains;
    for (int index = 0; index < pointCount; ++index)
    {
        if (!used[static_cast<size_t>(index)] && neighbors[static_cast<size_t>(index)].size() == 1)
        {
            chains.push_back(walk(index));
        }
    }
    for (int index = 0; index < pointCount; ++index)
    {
        if (!used[static_cast<size_t>(index)] && !neighbors[static_cast<size_t>(index)].empty())
        {
            chains.push_back(walk(index));
        }
    }
    return chains;
}
}

bool RobotOcctGeodesicFaceDiscretizer::discretize(
    const TopoDS_Face& face,
    double spacingMm,
    double sampleSpacingMm,
    bool zigzag,
    std::vector<RobotOcctEdgeSample>& outSamples,
    std::string& errorMessage)
{
    outSamples.clear();
    if (face.IsNull())
    {
        errorMessage = "Face is null";
        return false;
    }

    const double spacing = spacingMm > 1.0e-6 ? spacingMm : 10.0;
    const double sampleSpacing = sampleSpacingMm > 1.0e-6 ? sampleSpacingMm : spacing;
    const double deflection = std::max(0.2, spacing / 5.0);
    TopoDS_Face meshedFace = face;
    BRepMesh_IncrementalMesh mesher(meshedFace, deflection, Standard_False, 0.5, Standard_True);

    TopLoc_Location meshLocation;
    const Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(meshedFace, meshLocation);
    if (triangulation.IsNull() || triangulation->NbNodes() < 3 || triangulation->NbTriangles() < 1)
    {
        errorMessage = "面三角化失败";
        return false;
    }

    const gp_Trsf meshTransform = meshLocation.Transformation();
    const int nodeCount = triangulation->NbNodes();
    std::vector<gp_Pnt> nodes(static_cast<size_t>(nodeCount));
    for (int index = 1; index <= nodeCount; ++index)
    {
        nodes[static_cast<size_t>(index - 1)] = triangulation->Node(index).Transformed(meshTransform);
    }

    std::vector<std::vector<MeshEdge>> adjacency(static_cast<size_t>(nodeCount));
    auto connect = [&](int left, int right) {
        if (left == right || left < 0 || right < 0)
        {
            return;
        }
        const double length = nodes[static_cast<size_t>(left)].Distance(nodes[static_cast<size_t>(right)]);
        adjacency[static_cast<size_t>(left)].push_back(MeshEdge{right, length});
        adjacency[static_cast<size_t>(right)].push_back(MeshEdge{left, length});
    };

    const int triangleCount = triangulation->NbTriangles();
    std::vector<std::array<int, 3>> triangles(static_cast<size_t>(triangleCount));
    for (int index = 1; index <= triangleCount; ++index)
    {
        int first = 0;
        int second = 0;
        int third = 0;
        triangulation->Triangle(index).Get(first, second, third);
        const std::array<int, 3> triangle{first - 1, second - 1, third - 1};
        triangles[static_cast<size_t>(index - 1)] = triangle;
        connect(triangle[0], triangle[1]);
        connect(triangle[1], triangle[2]);
        connect(triangle[2], triangle[0]);
    }

    std::vector<char> isSource(static_cast<size_t>(nodeCount), 0);
    markLongestBoundarySource(nodes, triangles, isSource);
    if (std::find(isSource.begin(), isSource.end(), 1) == isSource.end())
    {
        errorMessage = "未找到网格外边界，无法建立测地源曲线";
        return false;
    }

    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> distance(static_cast<size_t>(nodeCount), infinity);
    std::priority_queue<QueueItem, std::vector<QueueItem>, QueueCompare> queue;
    for (int index = 0; index < nodeCount; ++index)
    {
        if (!isSource[static_cast<size_t>(index)])
        {
            continue;
        }
        distance[static_cast<size_t>(index)] = 0.0;
        queue.push(QueueItem{0.0, index});
    }
    while (!queue.empty())
    {
        const QueueItem item = queue.top();
        queue.pop();
        if (item.distance > distance[static_cast<size_t>(item.vertex)])
        {
            continue;
        }
        for (const MeshEdge& edge : adjacency[static_cast<size_t>(item.vertex)])
        {
            const double next = item.distance + edge.length;
            if (next < distance[static_cast<size_t>(edge.neighbor)])
            {
                distance[static_cast<size_t>(edge.neighbor)] = next;
                queue.push(QueueItem{next, edge.neighbor});
            }
        }
    }

    double maxDistance = 0.0;
    for (double value : distance)
    {
        if (std::isfinite(value))
        {
            maxDistance = std::max(maxDistance, value);
        }
    }
    if (maxDistance <= spacing)
    {
        errorMessage = "面太窄，等测地线未生成刀路，请减小曲面离散间距";
        return false;
    }

    TopLoc_Location surfaceLocation;
    const Handle(Geom_Surface) surface = BRep_Tool::Surface(meshedFace, surfaceLocation);
    const gp_Trsf surfaceTransform = surfaceLocation.Transformation();
    const gp_Trsf inverseTransform = surfaceTransform.Inverted();

    auto appendProjected = [&](const gp_Pnt& meshPoint) {
        gp_Pnt point = meshPoint;
        gp_Dir normal(0.0, 0.0, 1.0);
        if (!surface.IsNull())
        {
            const gp_Pnt localPoint = meshPoint.Transformed(inverseTransform);
            GeomAPI_ProjectPointOnSurf projector(localPoint, surface);
            if (projector.NbPoints() > 0)
            {
                double u = 0.0;
                double v = 0.0;
                projector.LowerDistanceParameters(u, v);
                gp_Vec du;
                gp_Vec dv;
                gp_Pnt onSurface;
                surface->D1(u, v, onSurface, du, dv);
                point = onSurface.Transformed(surfaceTransform);
                gp_Vec normalVector = du ^ dv;
                if (normalVector.Magnitude() > 1.0e-9)
                {
                    normalVector.Normalize();
                    if (meshedFace.Orientation() == TopAbs_REVERSED)
                    {
                        normalVector.Reverse();
                    }
                    normal = gp_Dir(normalVector).Transformed(surfaceTransform);
                }
            }
        }

        RobotOcctEdgeSample sample;
        sample.point = point;
        sample.tangent = normal;
        outSamples.push_back(sample);
    };

    int passIndex = 0;
    for (double level = spacing; level < maxDistance - 1.0e-6; level += spacing)
    {
        std::map<std::pair<int, int>, int> edgePoint;
        std::vector<gp_Pnt> isoPoints;
        std::vector<std::pair<int, int>> segments;
        auto pointOnEdge = [&](int first, int second) {
            if (first > second)
            {
                std::swap(first, second);
            }
            const std::pair<int, int> key(first, second);
            const auto found = edgePoint.find(key);
            if (found != edgePoint.end())
            {
                return found->second;
            }
            const gp_Pnt point = interpolatePoint(
                nodes[static_cast<size_t>(first)],
                nodes[static_cast<size_t>(second)],
                distance[static_cast<size_t>(first)],
                distance[static_cast<size_t>(second)],
                level);
            const int index = static_cast<int>(isoPoints.size());
            isoPoints.push_back(point);
            edgePoint.emplace(key, index);
            return index;
        };

        for (const std::array<int, 3>& triangle : triangles)
        {
            std::vector<int> crossings;
            const int corners[3] = {triangle[0], triangle[1], triangle[2]};
            for (int edgeIndex = 0; edgeIndex < 3; ++edgeIndex)
            {
                const int first = corners[edgeIndex];
                const int second = corners[(edgeIndex + 1) % 3];
                const double firstDistance = distance[static_cast<size_t>(first)];
                const double secondDistance = distance[static_cast<size_t>(second)];
                if (!std::isfinite(firstDistance) || !std::isfinite(secondDistance))
                {
                    continue;
                }
                if (!crossesLevel(firstDistance, secondDistance, level))
                {
                    continue;
                }
                crossings.push_back(pointOnEdge(first, second));
            }
            if (crossings.size() >= 2)
            {
                segments.emplace_back(crossings[0], crossings[1]);
            }
        }

        const std::vector<std::vector<int>> chains =
            orderIsolineChains(segments, static_cast<int>(isoPoints.size()));
        for (const std::vector<int>& chain : chains)
        {
            if (chain.size() < 2)
            {
                continue;
            }
            const bool reversePass = zigzag && (passIndex % 2) == 1;
            std::vector<gp_Pnt> chainPoints;
            chainPoints.reserve(chain.size());
            for (int index : chain)
            {
                chainPoints.push_back(isoPoints[static_cast<size_t>(index)]);
            }
            if (reversePass)
            {
                std::reverse(chainPoints.begin(), chainPoints.end());
            }
            const std::vector<gp_Pnt> sampled = resamplePolyline(chainPoints, sampleSpacing);
            for (const gp_Pnt& point : sampled)
            {
                appendProjected(point);
            }
            ++passIndex;
        }
    }

    if (outSamples.size() < 2)
    {
        errorMessage = "等测地线未生成有效点";
        return false;
    }
    return true;
}

namespace
{
struct WeldedFace
{
    TopoDS_Face face;
    Handle(Geom_Surface) surface;
    gp_Trsf surfaceTransform;
    gp_Trsf inverseTransform;
};

struct WeldKey
{
    long long x = 0;
    long long y = 0;
    long long z = 0;

    bool operator<(const WeldKey& other) const
    {
        return std::tie(x, y, z) < std::tie(other.x, other.y, other.z);
    }
};

WeldKey weldKey(const gp_Pnt& point)
{
    constexpr double scale = 100.0;
    return WeldKey{
        std::llround(point.X() * scale),
        std::llround(point.Y() * scale),
        std::llround(point.Z() * scale)};
}
} // namespace

bool RobotOcctGeodesicFaceDiscretizer::discretize(
    const std::vector<TopoDS_Face>& faces,
    double spacingMm,
    double sampleSpacingMm,
    bool zigzag,
    std::vector<RobotOcctEdgeSample>& outSamples,
    std::string& errorMessage)
{
    outSamples.clear();
    if (faces.size() < 2)
    {
        errorMessage = "合并离散至少需要两个曲面";
        return false;
    }
    if (faces.size() == 1)
    {
        return discretize(faces.front(), spacingMm, sampleSpacingMm, zigzag, outSamples, errorMessage);
    }

    const double spacing = spacingMm > 1.0e-6 ? spacingMm : 10.0;
    const double sampleSpacing = sampleSpacingMm > 1.0e-6 ? sampleSpacingMm : spacing;
    const double deflection = std::max(0.2, spacing / 5.0);

    std::vector<gp_Pnt> nodes;
    std::vector<std::array<int, 3>> triangles;
    std::vector<int> triangleFace;
    std::vector<WeldedFace> projectors;
    std::map<WeldKey, int> welded;

    for (const TopoDS_Face& face : faces)
    {
        if (face.IsNull())
        {
            continue;
        }
        TopoDS_Face meshedFace = face;
        BRepMesh_IncrementalMesh mesher(meshedFace, deflection, Standard_False, 0.5, Standard_True);
        TopLoc_Location meshLocation;
        const Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(meshedFace, meshLocation);
        if (triangulation.IsNull() || triangulation->NbNodes() < 3 || triangulation->NbTriangles() < 1)
        {
            continue;
        }

        WeldedFace projector;
        projector.face = meshedFace;
        TopLoc_Location surfaceLocation;
        projector.surface = BRep_Tool::Surface(meshedFace, surfaceLocation);
        projector.surfaceTransform = surfaceLocation.Transformation();
        projector.inverseTransform = projector.surfaceTransform.Inverted();
        const int faceIndex = static_cast<int>(projectors.size());
        projectors.push_back(projector);

        const gp_Trsf meshTransform = meshLocation.Transformation();
        std::vector<int> localToGlobal(static_cast<size_t>(triangulation->NbNodes()), -1);
        for (int index = 1; index <= triangulation->NbNodes(); ++index)
        {
            const gp_Pnt point = triangulation->Node(index).Transformed(meshTransform);
            const WeldKey key = weldKey(point);
            const auto found = welded.find(key);
            if (found != welded.end())
            {
                localToGlobal[static_cast<size_t>(index - 1)] = found->second;
                continue;
            }
            const int globalIndex = static_cast<int>(nodes.size());
            nodes.push_back(point);
            welded.emplace(key, globalIndex);
            localToGlobal[static_cast<size_t>(index - 1)] = globalIndex;
        }

        for (int index = 1; index <= triangulation->NbTriangles(); ++index)
        {
            int first = 0;
            int second = 0;
            int third = 0;
            triangulation->Triangle(index).Get(first, second, third);
            const std::array<int, 3> triangle{
                localToGlobal[static_cast<size_t>(first - 1)],
                localToGlobal[static_cast<size_t>(second - 1)],
                localToGlobal[static_cast<size_t>(third - 1)]};
            if (triangle[0] == triangle[1] || triangle[1] == triangle[2] || triangle[2] == triangle[0])
            {
                continue;
            }
            triangles.push_back(triangle);
            triangleFace.push_back(faceIndex);
        }
    }

    if (projectors.size() < 2 || nodes.size() < 3 || triangles.empty())
    {
        errorMessage = "连续曲面三角化失败";
        return false;
    }

    std::vector<std::vector<MeshEdge>> adjacency(nodes.size());
    auto connect = [&](int left, int right) {
        if (left == right || left < 0 || right < 0)
        {
            return;
        }
        const double length = nodes[static_cast<size_t>(left)].Distance(nodes[static_cast<size_t>(right)]);
        adjacency[static_cast<size_t>(left)].push_back(MeshEdge{right, length});
        adjacency[static_cast<size_t>(right)].push_back(MeshEdge{left, length});
    };
    for (const std::array<int, 3>& triangle : triangles)
    {
        connect(triangle[0], triangle[1]);
        connect(triangle[1], triangle[2]);
        connect(triangle[2], triangle[0]);
    }

    std::vector<char> isSource(nodes.size(), 0);
    markLongestBoundarySource(nodes, triangles, isSource);
    if (std::find(isSource.begin(), isSource.end(), 1) == isSource.end())
    {
        errorMessage = "未找到网格外边界，无法建立测地源曲线";
        return false;
    }

    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> distance(nodes.size(), infinity);
    std::priority_queue<QueueItem, std::vector<QueueItem>, QueueCompare> queue;
    for (int index = 0; index < static_cast<int>(nodes.size()); ++index)
    {
        if (!isSource[static_cast<size_t>(index)])
        {
            continue;
        }
        distance[static_cast<size_t>(index)] = 0.0;
        queue.push(QueueItem{0.0, index});
    }
    while (!queue.empty())
    {
        const QueueItem item = queue.top();
        queue.pop();
        if (item.distance > distance[static_cast<size_t>(item.vertex)])
        {
            continue;
        }
        for (const MeshEdge& edge : adjacency[static_cast<size_t>(item.vertex)])
        {
            const double next = item.distance + edge.length;
            if (next < distance[static_cast<size_t>(edge.neighbor)])
            {
                distance[static_cast<size_t>(edge.neighbor)] = next;
                queue.push(QueueItem{next, edge.neighbor});
            }
        }
    }

    double maxDistance = 0.0;
    for (double value : distance)
    {
        if (std::isfinite(value))
        {
            maxDistance = std::max(maxDistance, value);
        }
    }
    if (maxDistance <= spacing)
    {
        errorMessage = "面太窄，等测地线未生成刀路，请减小曲面离散间距";
        return false;
    }

    auto projectPoint = [&](const gp_Pnt& meshPoint, int faceIndex) {
        RobotOcctEdgeSample sample;
        sample.point = meshPoint;
        sample.tangent = gp_Dir(0.0, 0.0, 1.0);
        if (faceIndex < 0 || faceIndex >= static_cast<int>(projectors.size()))
        {
            return sample;
        }
        const WeldedFace& projector = projectors[static_cast<size_t>(faceIndex)];
        if (projector.surface.IsNull())
        {
            return sample;
        }
        const gp_Pnt localPoint = meshPoint.Transformed(projector.inverseTransform);
        GeomAPI_ProjectPointOnSurf surfaceProjector(localPoint, projector.surface);
        if (surfaceProjector.NbPoints() < 1)
        {
            return sample;
        }
        double u = 0.0;
        double v = 0.0;
        surfaceProjector.LowerDistanceParameters(u, v);
        gp_Vec du;
        gp_Vec dv;
        gp_Pnt onSurface;
        projector.surface->D1(u, v, onSurface, du, dv);
        sample.point = onSurface.Transformed(projector.surfaceTransform);
        gp_Vec normalVector = du ^ dv;
        if (normalVector.Magnitude() > 1.0e-9)
        {
            normalVector.Normalize();
            if (projector.face.Orientation() == TopAbs_REVERSED)
            {
                normalVector.Reverse();
            }
            sample.tangent = gp_Dir(normalVector).Transformed(projector.surfaceTransform);
        }
        return sample;
    };

    int passIndex = 0;
    for (double level = spacing; level < maxDistance - 1.0e-6; level += spacing)
    {
        std::map<std::pair<int, int>, int> edgePoint;
        std::vector<gp_Pnt> isoPoints;
        std::vector<int> isoFaces;
        std::vector<std::pair<int, int>> segments;
        auto pointOnEdge = [&](int first, int second, int faceIndex) {
            if (first > second)
            {
                std::swap(first, second);
            }
            const std::pair<int, int> key(first, second);
            const auto found = edgePoint.find(key);
            if (found != edgePoint.end())
            {
                return found->second;
            }
            const gp_Pnt point = interpolatePoint(
                nodes[static_cast<size_t>(first)],
                nodes[static_cast<size_t>(second)],
                distance[static_cast<size_t>(first)],
                distance[static_cast<size_t>(second)],
                level);
            const int index = static_cast<int>(isoPoints.size());
            isoPoints.push_back(point);
            isoFaces.push_back(faceIndex);
            edgePoint.emplace(key, index);
            return index;
        };

        for (size_t triangleIndex = 0; triangleIndex < triangles.size(); ++triangleIndex)
        {
            const std::array<int, 3>& triangle = triangles[triangleIndex];
            std::vector<int> crossings;
            const int corners[3] = {triangle[0], triangle[1], triangle[2]};
            for (int edgeIndex = 0; edgeIndex < 3; ++edgeIndex)
            {
                const int first = corners[edgeIndex];
                const int second = corners[(edgeIndex + 1) % 3];
                const double firstDistance = distance[static_cast<size_t>(first)];
                const double secondDistance = distance[static_cast<size_t>(second)];
                if (!std::isfinite(firstDistance) || !std::isfinite(secondDistance))
                {
                    continue;
                }
                if (!crossesLevel(firstDistance, secondDistance, level))
                {
                    continue;
                }
                crossings.push_back(pointOnEdge(first, second, triangleFace[triangleIndex]));
            }
            if (crossings.size() >= 2)
            {
                segments.emplace_back(crossings[0], crossings[1]);
            }
        }

        const std::vector<std::vector<int>> chains =
            orderIsolineChains(segments, static_cast<int>(isoPoints.size()));
        for (const std::vector<int>& chain : chains)
        {
            if (chain.size() < 2)
            {
                continue;
            }
            const bool reversePass = zigzag && (passIndex % 2) == 1;
            std::vector<int> ordered = chain;
            if (reversePass)
            {
                std::reverse(ordered.begin(), ordered.end());
            }
            std::vector<gp_Pnt> chainPoints;
            chainPoints.reserve(ordered.size());
            for (int index : ordered)
            {
                chainPoints.push_back(isoPoints[static_cast<size_t>(index)]);
            }
            const std::vector<gp_Pnt> sampled = resamplePolyline(chainPoints, sampleSpacing);
            for (const gp_Pnt& point : sampled)
            {
                int nearest = 0;
                double nearestDistance = 1.0e100;
                for (size_t index = 0; index < chainPoints.size(); ++index)
                {
                    const double current = point.Distance(chainPoints[index]);
                    if (current < nearestDistance)
                    {
                        nearestDistance = current;
                        nearest = static_cast<int>(index);
                    }
                }
                const int chainIndex = ordered[static_cast<size_t>(nearest)];
                outSamples.push_back(projectPoint(point, isoFaces[static_cast<size_t>(chainIndex)]));
            }
            ++passIndex;
        }
    }

    if (outSamples.size() < 2)
    {
        errorMessage = "等测地线未生成有效点";
        return false;
    }
    return true;
}
