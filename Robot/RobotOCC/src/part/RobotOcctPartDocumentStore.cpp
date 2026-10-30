#include "part/RobotOcctPartDocumentStore.h"

#include <algorithm>

RobotOcctPartDocument* RobotOcctPartDocumentStore::findDocument(const std::string& partId)
{
    for (auto& document : documents_)
    {
        if (document && document->partId() == partId)
        {
            return document.get();
        }
    }
    return nullptr;
}

const RobotOcctPartDocument* RobotOcctPartDocumentStore::findDocument(const std::string& partId) const
{
    for (const auto& document : documents_)
    {
        if (document && document->partId() == partId)
        {
            return document.get();
        }
    }
    return nullptr;
}

RobotOcctPartDocument* RobotOcctPartDocumentStore::documentForModel(const std::string& modelId)
{
    for (auto& document : documents_)
    {
        if (document && document->linkedModelId() == modelId)
        {
            return document.get();
        }
    }
    return nullptr;
}

const RobotOcctPartDocument* RobotOcctPartDocumentStore::documentForModel(const std::string& modelId) const
{
    for (const auto& document : documents_)
    {
        if (document && document->linkedModelId() == modelId)
        {
            return document.get();
        }
    }
    return nullptr;
}

RobotOcctPartDocument* RobotOcctPartDocumentStore::createNewPart(const std::string& partId)
{
    if (findDocument(partId))
    {
        return findDocument(partId);
    }

    documents_.push_back(RobotOcctPartDocument::createNew(partId));
    return documents_.back().get();
}

RobotOcctPartDocument* RobotOcctPartDocumentStore::attachImportPart(
    const std::string& partId,
    const std::string& modelId,
    const TopoDS_Shape& importedShape)
{
    if (RobotOcctPartDocument* existing = documentForModel(modelId))
    {
        return existing;
    }

    documents_.push_back(RobotOcctPartDocument::createFromImport(partId, modelId, importedShape));
    return documents_.back().get();
}

void RobotOcctPartDocumentStore::removeDocument(const std::string& partId)
{
    documents_.erase(
        std::remove_if(
            documents_.begin(),
            documents_.end(),
            [&partId](const auto& document) {
                return document && document->partId() == partId;
            }),
        documents_.end());
}

void RobotOcctPartDocumentStore::clear()
{
    documents_.clear();
}
