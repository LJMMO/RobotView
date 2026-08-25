#ifndef _ROBOTOCC_EDGE_CHAIN_BUILDER_H_
#define _ROBOTOCC_EDGE_CHAIN_BUILDER_H_
#include "RobotExport.h"

#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>

#include <string>
#include <vector>

/// 将多条 OCCT 边按端点连通性分组并构建有序 Wire（折线）。
class ROBOTOCC_API RobotOcctEdgeChainBuilder
{
public:
    /// 按端点连通性划分链；每条链内边顺序与折线走向一致（1-based 边索引）。
    static std::vector<std::vector<int>> partitionIntoConnectedChains(
        const TopoDS_Shape& shape,
        const std::vector<int>& oneBasedEdgeIndices,
        double toleranceMm,
        std::string& errorMessage);

    static bool buildOrderedWire(
        const TopoDS_Shape& shape,
        const std::vector<int>& orderedOneBasedEdgeIndices,
        TopoDS_Wire& outWire,
        double toleranceMm,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_EDGE_CHAIN_BUILDER_H_
