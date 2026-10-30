#include "part/RobotOcctEdgeChainBuilder.h"

#include "part/RobotOcctEdgePicker.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <Precision.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <unordered_map>
#include <vector>

namespace
{
struct EdgeEndpoints
{
    int index = 0;
    gp_Pnt start;
    gp_Pnt end;
};

bool pointsCoincident(const gp_Pnt& a, const gp_Pnt& b, const double tolerance)
{
    return a.Distance(b) <= tolerance;
}

bool fetchEdgeEndpoints(
    const TopoDS_Shape& shape,
    const int oneBasedIndex,
    EdgeEndpoints& outEndpoints,
    std::string& errorMessage)
{
    const TopoDS_Edge edge = RobotOcctEdgePicker::edgeByIndex(shape, oneBasedIndex);
    if (edge.IsNull())
    {
        errorMessage = "Edge index is invalid";
        return false;
    }

    BRepAdaptor_Curve curve(edge);
    if (!curve.Is3DCurve())
    {
        errorMessage = "Edge has no 3D curve";
        return false;
    }

    outEndpoints.index = oneBasedIndex;
    outEndpoints.start = curve.Value(curve.FirstParameter());
    outEndpoints.end = curve.Value(curve.LastParameter());
    return true;
}

bool edgesShareEndpoint(
    const EdgeEndpoints& left,
    const EdgeEndpoints& right,
    const double tolerance)
{
    return pointsCoincident(left.start, right.start, tolerance) ||
        pointsCoincident(left.start, right.end, tolerance) ||
        pointsCoincident(left.end, right.start, tolerance) ||
        pointsCoincident(left.end, right.end, tolerance);
}

class UnionFind
{
public:
    explicit UnionFind(const int count)
        : parent_(static_cast<size_t>(count))
    {
        for (int index = 0; index < count; ++index)
        {
            parent_[static_cast<size_t>(index)] = index;
        }
    }

    int find(int index)
    {
        while (parent_[static_cast<size_t>(index)] != index)
        {
            parent_[static_cast<size_t>(index)] = parent_[static_cast<size_t>(parent_[static_cast<size_t>(index)])];
            index = parent_[static_cast<size_t>(index)];
        }
        return index;
    }

    void unite(int left, int right)
    {
        const int rootLeft = find(left);
        const int rootRight = find(right);
        if (rootLeft != rootRight)
        {
            parent_[static_cast<size_t>(rootRight)] = rootLeft;
        }
    }

private:
    std::vector<int> parent_;
};

std::vector<int> orderConnectedEdges(
    const std::vector<EdgeEndpoints>& component,
    const double tolerance)
{
    if (component.empty())
    {
        return {};
    }
    if (component.size() == 1)
    {
        return {component.front().index};
    }

    std::vector<int> remaining;
    remaining.reserve(component.size());
    for (const EdgeEndpoints& edge : component)
    {
        remaining.push_back(edge.index);
    }

    auto findEdge = [&component](const int index) -> const EdgeEndpoints* {
        for (const EdgeEndpoints& edge : component)
        {
            if (edge.index == index)
            {
                return &edge;
            }
        }
        return nullptr;
    };

    auto removeIndex = [&remaining](const int index) {
        remaining.erase(
            std::remove(remaining.begin(), remaining.end(), index),
            remaining.end());
    };

    const EdgeEndpoints* firstEdge = findEdge(remaining.front());
    if (!firstEdge)
    {
        return {};
    }

    std::vector<int> ordered;
    ordered.push_back(firstEdge->index);
    removeIndex(firstEdge->index);
    gp_Pnt chainTip = firstEdge->end;

    while (!remaining.empty())
    {
        int nextIndex = -1;
        bool reverseNext = false;
        for (const int candidateIndex : remaining)
        {
            const EdgeEndpoints* candidate = findEdge(candidateIndex);
            if (!candidate)
            {
                continue;
            }

            if (pointsCoincident(chainTip, candidate->start, tolerance))
            {
                nextIndex = candidateIndex;
                reverseNext = false;
                break;
            }
            if (pointsCoincident(chainTip, candidate->end, tolerance))
            {
                nextIndex = candidateIndex;
                reverseNext = true;
                break;
            }
        }

        if (nextIndex < 0)
        {
            ordered.insert(ordered.end(), remaining.begin(), remaining.end());
            break;
        }

        const EdgeEndpoints* nextEdge = findEdge(nextIndex);
        if (!nextEdge)
        {
            break;
        }

        ordered.push_back(nextIndex);
        removeIndex(nextIndex);
        chainTip = reverseNext ? nextEdge->start : nextEdge->end;
    }

    return ordered;
}
} // namespace

std::vector<std::vector<int>> RobotOcctEdgeChainBuilder::partitionIntoConnectedChains(
    const TopoDS_Shape& shape,
    const std::vector<int>& oneBasedEdgeIndices,
    const double toleranceMm,
    std::string& errorMessage)
{
    errorMessage.clear();
    std::vector<std::vector<int>> chains;
    if (shape.IsNull() || oneBasedEdgeIndices.empty())
    {
        return chains;
    }

    const double tolerance = toleranceMm > 1.0e-6 ? toleranceMm : 1.0e-3;
    std::vector<EdgeEndpoints> edges;
    edges.reserve(oneBasedEdgeIndices.size());
    for (const int index : oneBasedEdgeIndices)
    {
        EdgeEndpoints endpoints;
        if (!fetchEdgeEndpoints(shape, index, endpoints, errorMessage))
        {
            chains.clear();
            return chains;
        }
        edges.push_back(endpoints);
    }

    UnionFind unionFind(static_cast<int>(edges.size()));
    for (size_t left = 0; left < edges.size(); ++left)
    {
        for (size_t right = left + 1; right < edges.size(); ++right)
        {
            if (edgesShareEndpoint(edges[left], edges[right], tolerance))
            {
                unionFind.unite(static_cast<int>(left), static_cast<int>(right));
            }
        }
    }

    std::unordered_map<int, std::vector<EdgeEndpoints>> components;
    components.reserve(edges.size());
    for (size_t index = 0; index < edges.size(); ++index)
    {
        components[unionFind.find(static_cast<int>(index))].push_back(edges[index]);
    }

    chains.reserve(components.size());
    for (const auto& entry : components)
    {
        chains.push_back(orderConnectedEdges(entry.second, tolerance));
    }

    std::sort(
        chains.begin(),
        chains.end(),
        [](const std::vector<int>& left, const std::vector<int>& right) {
            if (left.empty())
            {
                return false;
            }
            if (right.empty())
            {
                return true;
            }
            return left.front() < right.front();
        });
    return chains;
}

bool RobotOcctEdgeChainBuilder::buildOrderedWire(
    const TopoDS_Shape& shape,
    const std::vector<int>& orderedOneBasedEdgeIndices,
    TopoDS_Wire& outWire,
    const double toleranceMm,
    std::string& errorMessage)
{
    errorMessage.clear();
    outWire.Nullify();
    if (shape.IsNull() || orderedOneBasedEdgeIndices.empty())
    {
        errorMessage = "Cannot build wire from empty edge list";
        return false;
    }

    if (orderedOneBasedEdgeIndices.size() == 1)
    {
        const TopoDS_Edge edge = RobotOcctEdgePicker::edgeByIndex(shape, orderedOneBasedEdgeIndices.front());
        if (edge.IsNull())
        {
            errorMessage = "Edge index is invalid";
            return false;
        }

        BRepBuilderAPI_MakeWire wireMaker(edge);
        if (!wireMaker.IsDone())
        {
            errorMessage = "Failed to build wire from edge";
            return false;
        }
        outWire = wireMaker.Wire();
        return !outWire.IsNull();
    }

    const double tolerance = toleranceMm > 1.0e-6 ? toleranceMm : 1.0e-3;
    BRepBuilderAPI_MakeWire wireMaker;
    gp_Pnt chainTip;
    bool hasTip = false;

    for (const int index : orderedOneBasedEdgeIndices)
    {
        TopoDS_Edge edge = RobotOcctEdgePicker::edgeByIndex(shape, index);
        if (edge.IsNull())
        {
            errorMessage = "Edge index is invalid";
            return false;
        }

        BRepAdaptor_Curve curve(edge);
        const gp_Pnt start = curve.Value(curve.FirstParameter());
        const gp_Pnt end = curve.Value(curve.LastParameter());

        if (hasTip)
        {
            if (pointsCoincident(chainTip, end, tolerance))
            {
                edge = TopoDS::Edge(edge.Reversed());
                chainTip = start;
            }
            else if (!pointsCoincident(chainTip, start, tolerance))
            {
                errorMessage = "Edges are not connected end-to-end";
                return false;
            }
            else
            {
                chainTip = end;
            }
        }
        else
        {
            chainTip = end;
            hasTip = true;
        }

        wireMaker.Add(edge);
        if (!wireMaker.IsDone())
        {
            errorMessage = "Failed to append edge to wire";
            return false;
        }
    }

    outWire = wireMaker.Wire();
    return !outWire.IsNull();
}
