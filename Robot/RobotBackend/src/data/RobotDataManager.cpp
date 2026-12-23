#include "data/RobotDataManager.h"

#include <QRegularExpression>
#include <QUuid>

#include <algorithm>

namespace
{
    QString defaultParentIdForSide(RobotDataSide side)
    {
        return side == RobotDataSide::Frontend
            ? RobotDataManager::frontendRootObjectId()
            : RobotDataManager::backendRootObjectId();
    }
}

RobotDataManager::RobotDataManager(QObject* parent)
    : QObject(parent)
{
    ensureBuiltInRoots();
}

QString RobotDataManager::rootObjectId()
{
    return QStringLiteral("__robot_data_root__");
}

QString RobotDataManager::frontendRootObjectId()
{
    return QStringLiteral("__robot_data_frontend__");
}

QString RobotDataManager::backendRootObjectId()
{
    return QStringLiteral("__robot_data_backend__");
}

QString RobotDataManager::registerObject(
    RobotDataSide side,
    RobotDataKind kind,
    const QString& name,
    const QString& parentId,
    const QString& sourcePath,
    const QVariantMap& metadata,
    bool ensureUniqueName,
    const QString& preferredId)
{
    ensureBuiltInRoots();

    RobotDataObject object;
    object.id = preferredId.isEmpty()
        ? QUuid::createUuid().toString(QUuid::WithoutBraces)
        : preferredId;
    object.side = side;
    object.kind = kind;
    object.parentId = parentId.isEmpty() ? defaultParentIdForSide(side) : parentId;
    object.sourcePath = sourcePath;
    object.metadata = metadata;
    object.name = ensureUniqueName ? makeUniqueChildName(object.parentId, name) : name;

    upsertObject(object);
    return object.id;
}

bool RobotDataManager::upsertObject(const RobotDataObject& object)
{
    if (object.id.isEmpty())
    {
        return false;
    }

    ensureBuiltInRoots();

    RobotDataObject normalized = object;
    if (normalized.parentId.isEmpty() && normalized.id != rootObjectId())
    {
        normalized.parentId = defaultParentIdForSide(normalized.side);
    }

    objects_[normalized.id] = normalized;
    if (batchUpdateDepth_ > 0)
    {
        batchUpdateDirty_ = true;
    }
    else
    {
        Q_EMIT objectUpserted(normalized.id);
    }
    return true;
}

void RobotDataManager::beginBatchUpdate()
{
    ++batchUpdateDepth_;
}

void RobotDataManager::endBatchUpdate()
{
    if (batchUpdateDepth_ <= 0)
    {
        return;
    }
    --batchUpdateDepth_;
    if (batchUpdateDepth_ == 0 && batchUpdateDirty_)
    {
        batchUpdateDirty_ = false;
        Q_EMIT objectsReset();
    }
}

bool RobotDataManager::removeObject(const QString& id)
{
    if (!objects_.contains(id) ||
        id == rootObjectId() ||
        id == frontendRootObjectId() ||
        id == backendRootObjectId())
    {
        return false;
    }

    QStringList idsToRemove;
    collectDescendantIds(id, idsToRemove);
    idsToRemove.push_back(id);

    for (const QString& objectId : idsToRemove)
    {
        sceneModels_.remove(objectId);
        objects_.remove(objectId);
        if (batchUpdateDepth_ > 0)
        {
            batchUpdateDirty_ = true;
        }
        else
        {
            Q_EMIT objectRemoved(objectId);
        }
    }

    return true;
}

void RobotDataManager::clearBranch(RobotDataSide side)
{
    const QString branchId = side == RobotDataSide::Frontend
        ? frontendRootObjectId()
        : backendRootObjectId();

    QStringList childIds;
    for (const RobotDataObject& object : objects_)
    {
        if (object.parentId == branchId)
        {
            childIds.push_back(object.id);
        }
    }

    for (const QString& childId : childIds)
    {
        removeObject(childId);
    }

    Q_EMIT objectsReset();
}

bool RobotDataManager::contains(const QString& id) const
{
    return objects_.contains(id);
}

RobotDataObject RobotDataManager::objectById(const QString& id) const
{
    return objects_.value(id);
}

QList<RobotDataObject> RobotDataManager::childObjects(const QString& parentId) const
{
    QList<RobotDataObject> children;
    for (const RobotDataObject& object : objects_)
    {
        if (object.parentId == parentId)
        {
            children.push_back(object);
        }
    }

    std::sort(children.begin(), children.end(), [](const RobotDataObject& lhs, const RobotDataObject& rhs) {
        const int lhsOrder = lhs.metadata.value(QStringLiteral("order"), 999999).toInt();
        const int rhsOrder = rhs.metadata.value(QStringLiteral("order"), 999999).toInt();
        if (lhsOrder != rhsOrder)
        {
            return lhsOrder < rhsOrder;
        }
        return lhs.name.localeAwareCompare(rhs.name) < 0;
    });

    return children;
}

QList<RobotDataObject> RobotDataManager::allObjects() const
{
    return objects_.values();
}

QString RobotDataManager::makeUniqueChildName(const QString& parentId, const QString& baseName) const
{
    if (baseName.isEmpty())
    {
        return baseName;
    }

    int maxSuffix = -1;
    const QRegularExpression pattern(
        QStringLiteral("^%1(?:#(\\d+))?$").arg(QRegularExpression::escape(baseName)));

    for (const RobotDataObject& object : objects_)
    {
        if (object.parentId != parentId)
        {
            continue;
        }

        const QRegularExpressionMatch match = pattern.match(object.name);
        if (!match.hasMatch())
        {
            continue;
        }

        if (!match.captured(1).isEmpty())
        {
            maxSuffix = std::max(maxSuffix, match.captured(1).toInt());
        }
        else
        {
            maxSuffix = std::max(maxSuffix, 0);
        }
    }

    if (maxSuffix < 0)
    {
        return baseName;
    }

    return QStringLiteral("%1#%2").arg(baseName).arg(maxSuffix + 1);
}

void RobotDataManager::ensureBuiltInRoots()
{
    if (!objects_.contains(rootObjectId()))
    {
        RobotDataObject root;
        root.id = rootObjectId();
        root.name = QStringLiteral("数据管理器");
        root.side = RobotDataSide::Backend;
        root.kind = RobotDataKind::Root;
        objects_.insert(root.id, root);
    }

    if (!objects_.contains(frontendRootObjectId()))
    {
        RobotDataObject frontend;
        frontend.id = frontendRootObjectId();
        frontend.name = QStringLiteral("前端");
        frontend.side = RobotDataSide::Frontend;
        frontend.kind = RobotDataKind::Branch;
        frontend.parentId = rootObjectId();
        frontend.metadata.insert(QStringLiteral("order"), 0);
        objects_.insert(frontend.id, frontend);
    }

    if (!objects_.contains(backendRootObjectId()))
    {
        RobotDataObject backend;
        backend.id = backendRootObjectId();
        backend.name = QStringLiteral("后端");
        backend.side = RobotDataSide::Backend;
        backend.kind = RobotDataKind::Branch;
        backend.parentId = rootObjectId();
        backend.metadata.insert(QStringLiteral("order"), 1);
        objects_.insert(backend.id, backend);
    }
}

void RobotDataManager::collectDescendantIds(const QString& parentId, QStringList& ids) const
{
    for (const RobotDataObject& object : objects_)
    {
        if (object.parentId != parentId)
        {
            continue;
        }

        ids.push_back(object.id);
        collectDescendantIds(object.id, ids);
    }
}

QVariantMap RobotDataManager::buildSceneModelMetadata(const RobotSceneModel& model) const
{
    const Pose6d pose = model.pose();
    QVariantMap metadata;
    metadata.insert(QStringLiteral("类型"), model.kindLabel());
    metadata.insert(QStringLiteral("顶点数"), model.vertexCount());
    metadata.insert(QStringLiteral("三角面数"), model.triangleCount());
    if (model.kind() == RobotSceneModelKind::PointCloud)
    {
        metadata.insert(QStringLiteral("点数"), model.vertexCount());
    }
    metadata.insert(
        QStringLiteral("位置"),
        QStringLiteral("(%1, %2, %3)")
            .arg(pose.x, 0, 'f', 3)
            .arg(pose.y, 0, 'f', 3)
            .arg(pose.z, 0, 'f', 3));
    metadata.insert(
        QStringLiteral("旋转"),
        QStringLiteral("(%1, %2, %3)")
            .arg(pose.rx, 0, 'f', 3)
            .arg(pose.ry, 0, 'f', 3)
            .arg(pose.rz, 0, 'f', 3));
    return metadata;
}

void RobotDataManager::upsertSceneModelObject(const RobotSceneModel& model, const QString& parentId)
{
    RobotDataObject object;
    object.id = model.id();
    object.name = model.name();
    object.side = RobotDataSide::Backend;
    object.kind = robotDataKindFromSceneModelKind(model.kind());
    object.parentId = parentId.isEmpty() ? backendRootObjectId() : parentId;
    object.sourcePath = model.sourcePath();
    object.metadata = buildSceneModelMetadata(model);
    const RobotDataObject existing = objectById(model.id());
    if (existing.isValid())
    {
        QVariantMap kept = existing.metadata;
        for (auto it = object.metadata.cbegin(); it != object.metadata.cend(); ++it)
        {
            kept.insert(it.key(), it.value());
        }
        object.metadata = kept;
    }
    upsertObject(object);
}

QString RobotDataManager::registerSceneModel(
    const std::shared_ptr<RobotSceneModel>& model,
    const QString& parentId,
    bool ensureUniqueName)
{
    if (!model || model->id().isEmpty())
    {
        return QString();
    }

    ensureBuiltInRoots();

    std::shared_ptr<RobotSceneModel> storedModel = model;
    const QString resolvedParentId = parentId.isEmpty() ? backendRootObjectId() : parentId;
    if (ensureUniqueName)
    {
        storedModel->setName(makeUniqueChildName(resolvedParentId, model->name()));
    }

    sceneModels_.insert(storedModel->id(), storedModel);
    upsertSceneModelObject(*storedModel, resolvedParentId);
    return storedModel->id();
}

QString RobotDataManager::registerPointCloudModel(
    const std::shared_ptr<RobotSceneModel>& model,
    const QString& parentId,
    bool ensureUniqueName)
{
    if (!model || model->kind() != RobotSceneModelKind::PointCloud)
    {
        return QString();
    }
    return registerSceneModel(model, parentId, ensureUniqueName);
}

bool RobotDataManager::upsertSceneModel(const std::shared_ptr<RobotSceneModel>& model, const QString& parentId)
{
    if (!model || model->id().isEmpty())
    {
        return false;
    }

    sceneModels_.insert(model->id(), model);
    upsertSceneModelObject(*model, parentId);
    return true;
}

bool RobotDataManager::removeSceneModel(const QString& id)
{
    sceneModels_.remove(id);
    return removeObject(id);
}

void RobotDataManager::clearSceneModels(const QString& parentId)
{
    QStringList idsToRemove;
    for (auto it = sceneModels_.cbegin(); it != sceneModels_.cend(); ++it)
    {
        const RobotDataObject object = objectById(it.key());
        if (!parentId.isEmpty() && object.parentId != parentId)
        {
            continue;
        }
        idsToRemove.push_back(it.key());
    }

    for (const QString& id : idsToRemove)
    {
        removeSceneModel(id);
    }
}

std::shared_ptr<RobotSceneModel> RobotDataManager::sceneModel(const QString& id) const
{
    return sceneModels_.value(id);
}

std::shared_ptr<RobotSceneModel> RobotDataManager::pointCloudModel(const QString& id) const
{
    const auto model = sceneModel(id);
    if (!model || model->kind() != RobotSceneModelKind::PointCloud)
    {
        return nullptr;
    }
    return model;
}

QList<std::shared_ptr<RobotSceneModel>> RobotDataManager::sceneModels() const
{
    return sceneModels_.values();
}

void RobotDataManager::syncSceneModelPose(const QString& id, const Pose6d& pose)
{
    const auto it = sceneModels_.find(id);
    if (it == sceneModels_.end() || !it.value())
    {
        return;
    }

    it.value()->setPose(pose);

    RobotDataObject object = objectById(id);
    if (object.isValid())
    {
        const QVariantMap summary = buildSceneModelMetadata(*it.value());
        for (auto itSummary = summary.cbegin(); itSummary != summary.cend(); ++itSummary)
        {
            object.metadata.insert(itSummary.key(), itSummary.value());
        }
        upsertObject(object);
    }

    Q_EMIT sceneModelTransformChanged(id);
}
