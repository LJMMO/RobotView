#ifndef _ROBOTOCC_MESH_DATA_H_
#define _ROBOTOCC_MESH_DATA_H_
#include "RobotExport.h"

#include <cstdint>
#include <vector>

struct ROBOTOCC_API RobotOcctMeshData
{
    std::vector<float> vertices;
    std::vector<uint32_t> indices;
    std::vector<float> normals;

    bool empty() const
    {
        return vertices.empty() || indices.empty();
    }

    void clear()
    {
        vertices.clear();
        indices.clear();
        normals.clear();
    }
};

#endif // _ROBOTOCC_MESH_DATA_H_
