#include "ui/RobotDataManagerWidget.h"

#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"

#include <QHeaderView>
#include <QMenu>
#include <QStringList>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

namespace
{
    constexpr int kObjectIdRole = Qt::UserRole + 1;

    enum ColumnIndex
    {
        NameColumn = 0,
        KindColumn,
        DetailColumn,
        ColumnCount
    };

    QStringList columnHeaders()
    {
        return {
            QStringLiteral("名称"),
            QStringLiteral("类型"),
            QStringLiteral("详情")
        };
    }

    QString buildTooltip(const RobotDataObject& object)
    {
        QStringList lines;
        lines << QStringLiteral("ID: %1").arg(object.id);
        lines << QStringLiteral("类型: %1").arg(robotDataKindLabel(object.kind));
        lines << QStringLiteral("归属: %1").arg(robotDataSideLabel(object.side));
        if (!object.sourcePath.isEmpty())
        {
            lines << QStringLiteral("源文件: %1").arg(object.sourcePath);
        }

        for (auto it = object.metadata.constBegin(); it != object.metadata.constEnd(); ++it)
        {
            if (it.key() == RobotDataMetadataKey::order() ||
                it.key() == RobotDataMetadataKey::allowsClearChildren())
            {
                continue;
            }
            lines << QStringLiteral("%1: %2").arg(it.key(), it.value().toString());
        }

        return lines.join(QLatin1Char('\n'));
    }

    void applyObjectToItem(QTreeWidgetItem* item, const RobotDataObject& object)
    {
        item->setText(NameColumn, object.name);
        item->setText(KindColumn, robotDataKindLabel(object.kind));
        item->setText(DetailColumn, robotDataObjectDisplaySummary(object));
        item->setToolTip(NameColumn, buildTooltip(object));
        item->setToolTip(KindColumn, buildTooltip(object));
        item->setToolTip(DetailColumn, buildTooltip(object));
        item->setData(NameColumn, kObjectIdRole, object.id);
    }
}

RobotDataManagerWidget::RobotDataManagerWidget(QWidget* parent)
    : QWidget(parent)
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(8, 8, 8, 8);

    treeWidget_ = new QTreeWidget(this);
    treeWidget_->setColumnCount(ColumnCount);
    treeWidget_->setHeaderLabels(columnHeaders());
    treeWidget_->setRootIsDecorated(true);
    treeWidget_->setAlternatingRowColors(true);
    treeWidget_->setContextMenuPolicy(Qt::CustomContextMenu);
    treeWidget_->header()->setStretchLastSection(true);
    treeWidget_->header()->setSectionResizeMode(NameColumn, QHeaderView::ResizeToContents);
    treeWidget_->header()->setSectionResizeMode(KindColumn, QHeaderView::ResizeToContents);
    treeWidget_->header()->setSectionResizeMode(DetailColumn, QHeaderView::Stretch);
    rootLayout->addWidget(treeWidget_);

    connect(treeWidget_, &QTreeWidget::itemSelectionChanged, this, &RobotDataManagerWidget::onCurrentItemChanged);
    connect(treeWidget_, &QTreeWidget::customContextMenuRequested, this, &RobotDataManagerWidget::onCustomContextMenuRequested);
}

void RobotDataManagerWidget::setDataManager(RobotDataManager* manager)
{
    if (dataManager_ == manager)
    {
        rebuildTree();
        return;
    }

    if (dataManager_)
    {
        disconnect(dataManager_, nullptr, this, nullptr);
    }

    dataManager_ = manager;
    if (dataManager_)
    {
        connect(dataManager_, &RobotDataManager::objectsReset, this, &RobotDataManagerWidget::rebuildTree);
        connect(dataManager_, &RobotDataManager::objectUpserted, this, &RobotDataManagerWidget::rebuildTree);
        connect(dataManager_, &RobotDataManager::objectRemoved, this, &RobotDataManagerWidget::rebuildTree);
    }

    rebuildTree();
}

void RobotDataManagerWidget::rebuildTree()
{
    if (!treeWidget_)
    {
        return;
    }

    treeWidget_->clear();
    if (!dataManager_ || !dataManager_->contains(RobotDataManager::rootObjectId()))
    {
        return;
    }

    const RobotDataObject rootObject = dataManager_->objectById(RobotDataManager::rootObjectId());
    auto* rootItem = new QTreeWidgetItem(treeWidget_);
    applyObjectToItem(rootItem, rootObject);

    const QList<RobotDataObject> children = dataManager_->childObjects(rootObject.id);
    for (const RobotDataObject& child : children)
    {
        addObjectRecursive(rootItem, child);
    }

    rootItem->setExpanded(true);
    treeWidget_->expandToDepth(1);
    if (!selectedObjectId_.isEmpty())
    {
        selectObject(selectedObjectId_);
    }
}

void RobotDataManagerWidget::addObjectRecursive(QTreeWidgetItem* parentItem, const RobotDataObject& object)
{
    auto* item = new QTreeWidgetItem(parentItem);
    applyObjectToItem(item, object);

    const QList<RobotDataObject> children = dataManager_->childObjects(object.id);
    for (const RobotDataObject& child : children)
    {
        addObjectRecursive(item, child);
    }
}

void RobotDataManagerWidget::selectObject(const QString& objectId)
{
    selectedObjectId_ = objectId;
    if (!treeWidget_ || objectId.isEmpty())
    {
        return;
    }

    const QList<QTreeWidgetItem*> items = treeWidget_->findItems(QString(), Qt::MatchContains | Qt::MatchRecursive, NameColumn);
    for (QTreeWidgetItem* item : items)
    {
        if (item->data(NameColumn, kObjectIdRole).toString() == objectId)
        {
            treeWidget_->setCurrentItem(item);
            treeWidget_->scrollToItem(item);
            QTreeWidgetItem* parent = item->parent();
            while (parent)
            {
                parent->setExpanded(true);
                parent = parent->parent();
            }
            return;
        }
    }
}

void RobotDataManagerWidget::clearSelection()
{
    selectedObjectId_.clear();
    if (treeWidget_)
    {
        treeWidget_->clearSelection();
    }
}

void RobotDataManagerWidget::onCurrentItemChanged()
{
    if (!treeWidget_ || !dataManager_)
    {
        return;
    }

    QTreeWidgetItem* currentItem = treeWidget_->currentItem();
    if (!currentItem)
    {
        selectedObjectId_.clear();
        return;
    }

    const QString objectId = currentItem->data(NameColumn, kObjectIdRole).toString();
    selectedObjectId_ = objectId;
    const RobotDataObject object = dataManager_->objectById(objectId);
    if (isSceneObject(object))
    {
        Q_EMIT sceneObjectActivated(objectId);
    }
    else if (isDeviceObject(object))
    {
        Q_EMIT deviceObjectActivated(objectId);
    }
}

void RobotDataManagerWidget::onCustomContextMenuRequested(const QPoint& position)
{
    if (!treeWidget_ || !dataManager_)
    {
        return;
    }

    QTreeWidgetItem* item = treeWidget_->itemAt(position);
    if (!item)
    {
        return;
    }

    const QString objectId = item->data(NameColumn, kObjectIdRole).toString();
    const RobotDataObject object = dataManager_->objectById(objectId);

    QMenu menu(this);
    QAction* deleteAction = nullptr;
    QAction* clearSceneAction = nullptr;

    if (isDeviceObject(object))
    {
        deleteAction = menu.addAction(tr("删除"));
    }
    else if (isDeletableSceneObject(object))
    {
        // 场景对象（点云/CAD 等）可删；世界地板除外。
        deleteAction = menu.addAction(tr("删除"));
    }
    else if (object.metadata.value(RobotDataMetadataKey::allowsClearChildren()).toBool())
    {
        clearSceneAction = menu.addAction(tr("清空子项"));
    }

    if (!deleteAction && !clearSceneAction)
    {
        return;
    }

    QAction* triggered = menu.exec(treeWidget_->viewport()->mapToGlobal(position));
    if (triggered == deleteAction)
    {
        if (isDeviceObject(object))
        {
            Q_EMIT deviceObjectDeleteRequested(objectId);
        }
        else
        {
            Q_EMIT sceneObjectDeleteRequested(objectId);
        }
    }
    else if (triggered == clearSceneAction)
    {
        Q_EMIT clearSceneRequested();
    }
}

bool RobotDataManagerWidget::isSceneObject(const RobotDataObject& object) const
{
    return object.kind == RobotDataKind::PointCloud ||
           object.kind == RobotDataKind::CadModel ||
           object.kind == RobotDataKind::SceneObject ||
           object.kind == RobotDataKind::TrajectoryPoint;
}

bool RobotDataManagerWidget::isDeletableSceneObject(const RobotDataObject& object) const
{
    // 与 RobotWorldFloorGrid 约定 id 一致；地板不可删。
    if (object.id == QStringLiteral("__backend_world_floor__"))
    {
        return false;
    }
    return object.kind == RobotDataKind::PointCloud ||
           object.kind == RobotDataKind::CadModel ||
           object.kind == RobotDataKind::SceneObject;
}

bool RobotDataManagerWidget::isDeviceObject(const RobotDataObject& object) const
{
    return object.kind == RobotDataKind::RobotArm ||
           object.kind == RobotDataKind::Device;
}
