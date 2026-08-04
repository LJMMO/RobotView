#ifndef _ROBOTOCC_SOLID_STORE_H_
#define _ROBOTOCC_SOLID_STORE_H_
#include "RobotExport.h"

#include "solid/RobotOcctEditableSolid.h"

#include <memory>
#include <string>
#include <unordered_map>

#include <TopoDS_Shape.hxx>

// 按模型 ID 管理可编辑 CAD 实体（无 Qt 依赖）。
// 每个工作区（文档）持有一份，见 RobotOcctWorkspace。
class ROBOTOCC_API RobotOcctSolidStore
{
public:
    RobotOcctSolidStore() = default;

    RobotOcctSolidStore(const RobotOcctSolidStore&) = delete;
    RobotOcctSolidStore& operator=(const RobotOcctSolidStore&) = delete;

    bool registerSolid(const std::string& modelId, const TopoDS_Shape& shape, const std::string& sourcePath);
    bool registerPlaceholderSolid(const std::string& modelId, const std::string& sourcePath);
    bool hasSolid(const std::string& modelId) const;
    RobotOcctEditableSolid* findSolid(const std::string& modelId);
    const RobotOcctEditableSolid* findSolid(const std::string& modelId) const;
    bool updateShape(const std::string& modelId, const TopoDS_Shape& shape);
    bool restoreImportShape(const std::string& modelId);
    void removeSolid(const std::string& modelId);
    void clear();

private:
    std::unordered_map<std::string, std::shared_ptr<RobotOcctEditableSolid>> solids_;
};

#endif // _ROBOTOCC_SOLID_STORE_H_
