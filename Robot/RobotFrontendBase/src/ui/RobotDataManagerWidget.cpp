#include "ui/RobotDataManagerWidget.h"

#include "data/RobotDataManager.h"
#include "data/RobotDataObject.h"

#include <QApplication>
#include <QCursor>
#include <QHeaderView>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QSignalBlocker>
#include <QPalette>
#include <QStringList>
#include <QStyle>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

namespace
{
    constexpr int kObjectIdRole = Qt::UserRole + 1;
    constexpr int kEyeClickWidth = 22;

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

    QIcon dockEyeIcon(bool visible)
    {
        QPixmap pixmap(16, 16);
        pixmap.fill(Qt::transparent);

        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing, true);

        const QColor stroke = QApplication::palette().color(QPalette::Text);
        QPen pen(stroke);
        pen.setWidthF(1.2);
        painter.setPen(pen);
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(QRectF(1.5, 4.0, 13.0, 8.0));

        if (visible)
        {
            painter.setBrush(stroke);
            painter.drawEllipse(QRectF(6.0, 6.0, 4.0, 4.0));
        }
        else
        {
            pen.setWidthF(1.4);
            painter.setPen(pen);
            painter.drawLine(QPointF(2.0, 12.0), QPointF(14.0, 4.0));
        }

        return QIcon(pixmap);
    }

    bool shouldSkipDataManagerObject(const RobotDataObject& object)
    {
        return object.kind == RobotDataKind::Page ||
               object.id == QStringLiteral("__frontend_pages__");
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

        if (object.kind == RobotDataKind::Dock)
        {
            const bool visible = object.metadata.value(RobotDataMetadataKey::dockVisible(), true).toBool();
            const bool pinned = object.metadata.value(RobotDataMetadataKey::dockPinned(), false).toBool();
            lines << QStringLiteral("显示: %1").arg(visible ? QStringLiteral("是") : QStringLiteral("否"));
            if (pinned)
            {
                lines << QStringLiteral("固定显示");
            }
        }

        for (auto it = object.metadata.constBegin(); it != object.metadata.constEnd(); ++it)
        {
            if (it.key() == RobotDataMetadataKey::order() ||
                it.key() == RobotDataMetadataKey::allowsClearChildren() ||
                it.key() == RobotDataMetadataKey::dockVisible() ||
                it.key() == RobotDataMetadataKey::dockPinned() ||
                it.key() == RobotDataMetadataKey::dockWidgetObjectName() ||
                it.key() == QStringLiteral("instructions") ||
                it.key() == QStringLiteral("programSet"))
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

        if (object.kind == RobotDataKind::Dock)
        {
            const bool visible = object.metadata.value(RobotDataMetadataKey::dockVisible(), true).toBool();
            item->setIcon(NameColumn, dockEyeIcon(visible));
        }
        else
        {
            item->setIcon(NameColumn, QIcon());
        }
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
    treeWidget_->viewport()->installEventFilter(this);
}

bool RobotDataManagerWidget::eventFilter(QObject* watched, QEvent* event)
{
    if (treeWidget_ && watched == treeWidget_->viewport() && event->type() == QEvent::MouseButtonPress)
    {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent->button() == Qt::LeftButton)
        {
            QTreeWidgetItem* item = treeWidget_->itemAt(mouseEvent->pos());
            if (item && handleDockEyeClick(item, mouseEvent->pos()))
            {
                return true;
            }

            if (!item)
            {
                if (!selectedObjectId_.isEmpty() || treeWidget_->currentItem())
                {
                    clearSelection();
                    Q_EMIT objectSelectionCleared();
                }
                return false;
            }
        }
    }

    return QWidget::eventFilter(watched, event);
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
    if (shouldSkipDataManagerObject(object))
    {
        const QList<RobotDataObject> children = dataManager_->childObjects(object.id);
        for (const RobotDataObject& child : children)
        {
            addObjectRecursive(parentItem, child);
        }
        return;
    }

    auto* item = new QTreeWidgetItem(parentItem);
    applyObjectToItem(item, object);

    const QList<RobotDataObject> children = dataManager_->childObjects(object.id);
    for (const RobotDataObject& child : children)
    {
        addObjectRecursive(item, child);
    }
}

QTreeWidgetItem* RobotDataManagerWidget::findTreeItemByObjectId(
    QTreeWidgetItem* item,
    const QString& objectId) const
{
    if (!item)
    {
        return nullptr;
    }

    if (item->data(NameColumn, kObjectIdRole).toString() == objectId)
    {
        return item;
    }

    for (int index = 0; index < item->childCount(); ++index)
    {
        if (QTreeWidgetItem* found = findTreeItemByObjectId(item->child(index), objectId))
        {
            return found;
        }
    }

    return nullptr;
}

void RobotDataManagerWidget::selectObject(const QString& objectId)
{
    selectedObjectId_ = objectId;
    if (!treeWidget_ || objectId.isEmpty())
    {
        return;
    }

	QTreeWidgetItem* rootItem = treeWidget_->topLevelItem(0);
	QTreeWidgetItem* item = findTreeItemByObjectId(rootItem, objectId);
	if (!item)
	{
		return;
	}

	treeWidget_->setCurrentItem(item);
	treeWidget_->scrollToItem(item);
	QTreeWidgetItem* parent = item->parent();
	while (parent)
	{
		parent->setExpanded(true);
		parent = parent->parent();
	}
}

void RobotDataManagerWidget::clearSelection()
{
    selectedObjectId_.clear();
    if (!treeWidget_)
    {
        return;
    }

    // 只清选中高亮不够，currentItem 还在时树和属性页仍会显示上一次对象。
    const QSignalBlocker blocker(treeWidget_);
    treeWidget_->clearSelection();
    treeWidget_->setCurrentItem(nullptr);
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
    QAction* visibilityAction = nullptr;
    QAction* exportPlyAction = nullptr;
    bool showObject = true;

    if (object.kind == RobotDataKind::PointCloud)
    {
        exportPlyAction = menu.addAction(tr("导出为 PLY..."));
    }

    if (isDeletableSceneObject(object))
    {
        showObject = !object.metadata.value(RobotDataMetadataKey::sceneVisible(), true).toBool();
        visibilityAction = menu.addAction(showObject ? tr("显示") : tr("隐藏"));
    }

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

    if (!deleteAction && !clearSceneAction && !visibilityAction && !exportPlyAction)
    {
        return;
    }

    QAction* triggered = menu.exec(treeWidget_->viewport()->mapToGlobal(position));
    // 悬停到菜单项后，在菜单外（例如三维场景）按下鼠标时，Qt 仍可能返回当前高亮项。
    // 只有松开时指针还在菜单上，才执行删除、显隐或清空。
    if (!triggered || !menu.rect().contains(menu.mapFromGlobal(QCursor::pos())))
    {
        return;
    }
    if (triggered == exportPlyAction)
    {
        Q_EMIT pointCloudExportRequested(objectId);
        return;
    }
    if (triggered == visibilityAction)
    {
        Q_EMIT sceneObjectVisibilityRequested(objectId, showObject);
        return;
    }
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

bool RobotDataManagerWidget::isDockObject(const RobotDataObject& object) const
{
    return object.kind == RobotDataKind::Dock;
}

bool RobotDataManagerWidget::handleDockEyeClick(QTreeWidgetItem* item, const QPoint& viewportPos)
{
    if (!treeWidget_ || !dataManager_ || !item)
    {
        return false;
    }

    const QString objectId = item->data(NameColumn, kObjectIdRole).toString();
    const RobotDataObject object = dataManager_->objectById(objectId);
    if (!isDockObject(object))
    {
        return false;
    }

    if (object.metadata.value(RobotDataMetadataKey::dockPinned(), false).toBool())
    {
        return false;
    }

    const QRect itemRect = treeWidget_->visualItemRect(item);
    if (viewportPos.x() - itemRect.left() > kEyeClickWidth)
    {
        return false;
    }

    Q_EMIT dockVisibilityToggleRequested(objectId);
    return true;
}
