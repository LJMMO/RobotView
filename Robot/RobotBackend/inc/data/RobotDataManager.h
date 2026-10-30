#ifndef _ROBOTBACKEND_DATA_MANAGER_H_
#define _ROBOTBACKEND_DATA_MANAGER_H_
#include "RobotExport.h"

#include "data/RobotDataObject.h"
#include "model/RobotSceneModel.h"

#include <QObject>
#include <QMap>
#include <QList>
#include <QStringList>

#include <memory>

class ROBOTBACKEND_API RobotDataManager : public QObject
{
    Q_OBJECT

public:
    explicit RobotDataManager(QObject* parent = nullptr);

    static QString rootObjectId();
    static QString frontendRootObjectId();
    static QString backendRootObjectId();

    QString registerObject(
        RobotDataSide side,
        RobotDataKind kind,
        const QString& name,
        const QString& parentId = QString(),
        const QString& sourcePath = QString(),
        const QVariantMap& metadata = QVariantMap(),
        bool ensureUniqueName = false,
        const QString& preferredId = QString());

    bool upsertObject(const RobotDataObject& object);
    bool removeObject(const QString& id);
    /// 批量写入期间不逐条发 objectUpserted / objectRemoved，结束时发一次 objectsReset。
    void beginBatchUpdate();
    void endBatchUpdate();
    void clearBranch(RobotDataSide side);

    bool contains(const QString& id) const;
    RobotDataObject objectById(const QString& id) const;
    QList<RobotDataObject> childObjects(const QString& parentId) const;
    QList<RobotDataObject> allObjects() const;
    QString makeUniqueChildName(const QString& parentId, const QString& baseName) const;

    QString registerSceneModel(
        const std::shared_ptr<RobotSceneModel>& model,
        const QString& parentId = QString(),
        bool ensureUniqueName = false);
    QString registerPointCloudModel(
        const std::shared_ptr<RobotSceneModel>& model,
        const QString& parentId = QString(),
        bool ensureUniqueName = false);
    bool upsertSceneModel(const std::shared_ptr<RobotSceneModel>& model, const QString& parentId = QString());
    bool removeSceneModel(const QString& id);
    void clearSceneModels(const QString& parentId = QString());
    std::shared_ptr<RobotSceneModel> sceneModel(const QString& id) const;
    std::shared_ptr<RobotSceneModel> pointCloudModel(const QString& id) const;
    QList<std::shared_ptr<RobotSceneModel>> sceneModels() const;
    void syncSceneModelPose(const QString& id, const Pose6d& pose);

signals:
    void objectsReset();
    void objectUpserted(const QString& id);
    void objectRemoved(const QString& id);
    void sceneModelTransformChanged(const QString& id);

private:
    void ensureBuiltInRoots();
    void collectDescendantIds(const QString& parentId, QStringList& ids) const;
    QVariantMap buildSceneModelMetadata(const RobotSceneModel& model) const;
    void upsertSceneModelObject(const RobotSceneModel& model, const QString& parentId);

    QMap<QString, RobotDataObject> objects_;
    QMap<QString, std::shared_ptr<RobotSceneModel>> sceneModels_;
    int batchUpdateDepth_ = 0;
    bool batchUpdateDirty_ = false;
};

#endif // _ROBOTBACKEND_DATA_MANAGER_H_
