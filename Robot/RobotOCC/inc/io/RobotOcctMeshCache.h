#ifndef _ROBOTOCC_MESH_CACHE_H_
#define _ROBOTOCC_MESH_CACHE_H_
#include "RobotExport.h"

#include "mesh/RobotOcctMeshData.h"

#include <memory>
#include <string>
#include <vector>

/// 按文件路径 + 修改时间缓存已解析网格，避免重复 I/O 与解析。
class ROBOTOCC_API RobotOcctMeshCache
{
public:
    static bool getOrLoad(
        const std::string& filePath,
        RobotOcctMeshData& outMesh,
        std::string& errorMessage);

    /// 命中缓存时只增加引用，不拷贝顶点。调用方只读。
    static std::shared_ptr<const RobotOcctMeshData> sharedMeshForPath(
        const std::string& filePath,
        std::string& errorMessage);

    /// 返回导入时记下的坐标绝对值，不拷贝网格。
    static double maxAbsCoordinateForPath(const std::string& filePath);

    /// 并行预热多个 mesh 文件（线程安全）。
    static void warmPaths(const std::vector<std::string>& filePaths);

    static void clear();
};

#endif // _ROBOTOCC_MESH_CACHE_H_
