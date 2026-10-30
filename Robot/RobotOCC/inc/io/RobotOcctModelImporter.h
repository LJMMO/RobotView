#ifndef _ROBOTOCC_MODEL_IMPORTER_H_
#define _ROBOTOCC_MODEL_IMPORTER_H_
#include "RobotExport.h"

#include "mesh/RobotOcctMeshData.h"

#include <string>

class TopoDS_Shape;

class ROBOTOCC_API RobotOcctModelImporter
{
public:
    static bool importFile(const std::string& filePath, RobotOcctMeshData& mesh, std::string& errorMessage);

    // STEP/IGES/BREP：输出 BRep 实体 + 网格；STL 仅网格。
    static bool importCadWithSolid(
        const std::string& filePath,
        RobotOcctMeshData& mesh,
        TopoDS_Shape& outShape,
        bool& hasBrepSolid,
        std::string& errorMessage);

    static bool tessellateShape(
        const TopoDS_Shape& shape,
        RobotOcctMeshData& mesh,
        std::string& errorMessage);

    // 直接读取实体上已有的三角化数据，不重新网格化。
    static bool extractTriangulation(
        const TopoDS_Shape& shape,
        RobotOcctMeshData& mesh,
        std::string& errorMessage);

    static std::string supportedFormatsFilter();
};

#endif // _ROBOTOCC_MODEL_IMPORTER_H_
