#ifndef _ROBOTOCC_EDITABLE_SOLID_H_
#define _ROBOTOCC_EDITABLE_SOLID_H_
#include "RobotExport.h"

#include "mesh/RobotOcctMeshData.h"

#include <string>

#include <TopoDS_Shape.hxx>

// 可编辑 CAD 实体：保留 OCCT BRep，供布尔切除与重网格化。
class ROBOTOCC_API RobotOcctEditableSolid
{
public:
    RobotOcctEditableSolid() = default;
    RobotOcctEditableSolid(TopoDS_Shape shape, std::string sourcePath);

    bool isValid() const;
    const TopoDS_Shape& shape() const { return shape_; }
    const std::string& sourcePath() const { return sourcePath_; }

    void setShape(const TopoDS_Shape& shape);
    void setSourcePath(const std::string& sourcePath) { sourcePath_ = sourcePath; }

    bool hasImportSnapshot() const { return !importShape_.IsNull(); }
    bool restoreToImportShape();
    bool tessellate(RobotOcctMeshData& mesh, std::string& errorMessage) const;

private:
    TopoDS_Shape shape_;
    TopoDS_Shape importShape_;
    std::string sourcePath_;
};

#endif // _ROBOTOCC_EDITABLE_SOLID_H_
