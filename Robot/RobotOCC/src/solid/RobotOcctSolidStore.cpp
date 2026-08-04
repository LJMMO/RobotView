#include "solid/RobotOcctSolidStore.h"

#include <BRepPrimAPI_MakeBox.hxx>

bool RobotOcctSolidStore::registerSolid(
    const std::string& modelId,
    const TopoDS_Shape& shape,
    const std::string& sourcePath)
{
    if (modelId.empty() || shape.IsNull())
    {
        return false;
    }

    auto solid = std::make_shared<RobotOcctEditableSolid>(shape, sourcePath);
    solids_[modelId] = std::move(solid);
    return true;
}

bool RobotOcctSolidStore::registerPlaceholderSolid(
    const std::string& modelId,
    const std::string& sourcePath)
{
    if (modelId.empty())
    {
        return false;
    }

    const TopoDS_Shape placeholder = BRepPrimAPI_MakeBox(0.001, 0.001, 0.001).Shape();
    auto solid = std::make_shared<RobotOcctEditableSolid>(placeholder, sourcePath);
    solids_[modelId] = std::move(solid);
    return true;
}

bool RobotOcctSolidStore::hasSolid(const std::string& modelId) const
{
    const auto it = solids_.find(modelId);
    return it != solids_.end() && it->second && it->second->isValid();
}

RobotOcctEditableSolid* RobotOcctSolidStore::findSolid(const std::string& modelId)
{
    const auto it = solids_.find(modelId);
    if (it == solids_.end())
    {
        return nullptr;
    }
    return it->second.get();
}

const RobotOcctEditableSolid* RobotOcctSolidStore::findSolid(const std::string& modelId) const
{
    const auto it = solids_.find(modelId);
    if (it == solids_.end())
    {
        return nullptr;
    }
    return it->second.get();
}

bool RobotOcctSolidStore::updateShape(const std::string& modelId, const TopoDS_Shape& shape)
{
    RobotOcctEditableSolid* solid = findSolid(modelId);
    if (!solid || shape.IsNull())
    {
        return false;
    }

    solid->setShape(shape);
    return true;
}

bool RobotOcctSolidStore::restoreImportShape(const std::string& modelId)
{
    RobotOcctEditableSolid* solid = findSolid(modelId);
    if (!solid)
    {
        return false;
    }

    return solid->restoreToImportShape();
}

void RobotOcctSolidStore::removeSolid(const std::string& modelId)
{
    solids_.erase(modelId);
}

void RobotOcctSolidStore::clear()
{
    solids_.clear();
}
