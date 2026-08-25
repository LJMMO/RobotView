#ifndef _ROBOTOCC_FACE_HIGHLIGHT_MESH_H_
#define _ROBOTOCC_FACE_HIGHLIGHT_MESH_H_
#include "RobotExport.h"

#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>

#include <cstdint>
#include <vector>

/// 为视口悬停高亮生成单面三角网格（shape 坐标系，mm）。
class ROBOTOCC_API RobotOcctFaceHighlightMesh
{
public:
    static bool buildMesh(
        const TopoDS_Face& face,
        std::vector<gp_Pnt>& outVertices,
        std::vector<uint32_t>& outIndices);
};

#endif // _ROBOTOCC_FACE_HIGHLIGHT_MESH_H_
