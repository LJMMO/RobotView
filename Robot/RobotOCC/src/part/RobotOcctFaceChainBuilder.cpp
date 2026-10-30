#include "part/RobotOcctFaceChainBuilder.h"

#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace
{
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
} // namespace

std::vector<std::vector<int>> RobotOcctFaceChainBuilder::partitionIntoConnectedGroups(
    const TopoDS_Shape& shape,
    const std::vector<int>& oneBasedFaceIndices,
    std::string& errorMessage)
{
    errorMessage.clear();
    std::vector<std::vector<int>> groups;
    if (shape.IsNull() || oneBasedFaceIndices.empty())
    {
        return groups;
    }

    TopTools_IndexedMapOfShape faceMap;
    TopExp::MapShapes(shape, TopAbs_FACE, faceMap);

    std::unordered_set<int> selectedFaces;
    selectedFaces.reserve(oneBasedFaceIndices.size());
    for (const int index : oneBasedFaceIndices)
    {
        if (index <= 0 || index > faceMap.Extent())
        {
            errorMessage = "Face index is invalid";
            return {};
        }
        selectedFaces.insert(index);
    }

    TopTools_IndexedDataMapOfShapeListOfShape edgeFaceMap;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaceMap);

    std::unordered_map<int, int> indexToLocal;
    indexToLocal.reserve(oneBasedFaceIndices.size());
    for (size_t local = 0; local < oneBasedFaceIndices.size(); ++local)
    {
        indexToLocal[oneBasedFaceIndices[local]] = static_cast<int>(local);
    }

    UnionFind unionFind(static_cast<int>(oneBasedFaceIndices.size()));
    for (int edgeIndex = 1; edgeIndex <= edgeFaceMap.Extent(); ++edgeIndex)
    {
        std::vector<int> adjacentSelected;
        const TopTools_ListOfShape& faceList = edgeFaceMap.FindFromIndex(edgeIndex);
        for (TopTools_ListIteratorOfListOfShape iterator(faceList); iterator.More(); iterator.Next())
        {
            const int faceIndex = faceMap.FindIndex(iterator.Value());
            if (selectedFaces.count(faceIndex) != 0)
            {
                adjacentSelected.push_back(faceIndex);
            }
        }

        for (size_t left = 1; left < adjacentSelected.size(); ++left)
        {
            unionFind.unite(
                indexToLocal[adjacentSelected[0]],
                indexToLocal[adjacentSelected[left]]);
        }
    }

    std::unordered_map<int, std::vector<int>> components;
    components.reserve(oneBasedFaceIndices.size());
    for (size_t local = 0; local < oneBasedFaceIndices.size(); ++local)
    {
        components[unionFind.find(static_cast<int>(local))].push_back(oneBasedFaceIndices[local]);
    }

    groups.reserve(components.size());
    for (const auto& entry : components)
    {
        groups.push_back(entry.second);
    }

    std::sort(
        groups.begin(),
        groups.end(),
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
    return groups;
}
