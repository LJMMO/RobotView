#ifndef _ROBOTOCC_PART_DOCUMENT_STORE_H_
#define _ROBOTOCC_PART_DOCUMENT_STORE_H_
#include "RobotExport.h"

#include "part/RobotOcctPartDocument.h"

#include <memory>
#include <string>

// 每个工作区（文档）持有一份，见 RobotOcctWorkspace。
class ROBOTOCC_API RobotOcctPartDocumentStore
{
public:
    RobotOcctPartDocumentStore() = default;

    RobotOcctPartDocumentStore(const RobotOcctPartDocumentStore&) = delete;
    RobotOcctPartDocumentStore& operator=(const RobotOcctPartDocumentStore&) = delete;
    RobotOcctPartDocumentStore(RobotOcctPartDocumentStore&&) noexcept = default;
    RobotOcctPartDocumentStore& operator=(RobotOcctPartDocumentStore&&) noexcept = default;

    RobotOcctPartDocument* findDocument(const std::string& partId);
    const RobotOcctPartDocument* findDocument(const std::string& partId) const;

    RobotOcctPartDocument* documentForModel(const std::string& modelId);
    const RobotOcctPartDocument* documentForModel(const std::string& modelId) const;

    RobotOcctPartDocument* createNewPart(const std::string& partId);
    RobotOcctPartDocument* attachImportPart(
        const std::string& partId,
        const std::string& modelId,
        const TopoDS_Shape& importedShape);

    void removeDocument(const std::string& partId);
    void clear();

private:
    std::vector<std::unique_ptr<RobotOcctPartDocument>> documents_;
};

#endif // _ROBOTOCC_PART_DOCUMENT_STORE_H_
