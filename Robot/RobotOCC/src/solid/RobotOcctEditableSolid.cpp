#include "solid/RobotOcctEditableSolid.h"

#include "io/RobotOcctModelImporter.h"

RobotOcctEditableSolid::RobotOcctEditableSolid(TopoDS_Shape shape, std::string sourcePath)
    : shape_(std::move(shape))
    , importShape_(shape_)
    , sourcePath_(std::move(sourcePath))
{
}

bool RobotOcctEditableSolid::isValid() const
{
    return !shape_.IsNull();
}

void RobotOcctEditableSolid::setShape(const TopoDS_Shape& shape)
{
    shape_ = shape;
}

bool RobotOcctEditableSolid::restoreToImportShape()
{
    if (importShape_.IsNull())
    {
        return false;
    }

    shape_ = importShape_;
    return true;
}

bool RobotOcctEditableSolid::tessellate(RobotOcctMeshData& mesh, std::string& errorMessage) const
{
    if (!isValid())
    {
        errorMessage = "CAD 实体无效";
        return false;
    }

    return RobotOcctModelImporter::tessellateShape(shape_, mesh, errorMessage);
}
