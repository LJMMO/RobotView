#ifndef _ROBOTOCC_FACE_CHAIN_BUILDER_H_
#define _ROBOTOCC_FACE_CHAIN_BUILDER_H_
#include "RobotExport.h"

#include <TopoDS_Shape.hxx>

#include <string>
#include <vector>

/// 按共享边连通性将多个面索引分组（1-based 面索引）。
class ROBOTOCC_API RobotOcctFaceChainBuilder
{
public:
    static std::vector<std::vector<int>> partitionIntoConnectedGroups(
        const TopoDS_Shape& shape,
        const std::vector<int>& oneBasedFaceIndices,
        std::string& errorMessage);
};

#endif // _ROBOTOCC_FACE_CHAIN_BUILDER_H_
