#include "ui/RobotTpStrategyPropertyPanel.h"

#include "planning/RobotTpStrategyParamSchema.h"
#include "planning/RobotTpStrategyProcessCatalog.h"

#include "qtvariantproperty.h"
#include "qttreepropertybrowser.h"

#include <QApplication>
#include <QAction>
#include <QDir>
#include <QDrag>
#include <QDragEnterEvent>
#include <QDragLeaveEvent>
#include <QDragMoveEvent>
#include <QDropEvent>
#include <QFileInfo>
#include <QHeaderView>
#include <QMenu>
#include <QMimeData>
#include <QMouseEvent>
#include <QPainter>
#include <QTreeWidget>
#include <QVBoxLayout>

namespace
{
constexpr const char* kNodeIndexMime = "application/x-robot-tp-node-index";

/// 拖动时显示的水平插入线（带两端三角，比系统 drop indicator 更醒目）。
class TpDropInsertIndicator : public QWidget
{
public:
    explicit TpDropInsertIndicator(QWidget* parent = nullptr)
        : QWidget(parent)
    {
        setAttribute(Qt::WA_TransparentForMouseEvents);
        setFixedHeight(10);
        hide();
    }

protected:
    void paintEvent(QPaintEvent* /*event*/) override
    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        const QColor color(0, 120, 212);
        const int midY = height() / 2;
        painter.setPen(QPen(color, 3, Qt::SolidLine, Qt::FlatCap));
        painter.drawLine(10, midY, width() - 10, midY);

        painter.setBrush(color);
        painter.setPen(Qt::NoPen);
        const QPoint left[3] = {
            QPoint(0, midY),
            QPoint(8, midY - 4),
            QPoint(8, midY + 4)};
        const QPoint right[3] = {
            QPoint(width() - 1, midY),
            QPoint(width() - 9, midY - 4),
            QPoint(width() - 9, midY + 4)};
        painter.drawPolygon(left, 3);
        painter.drawPolygon(right, 3);
    }
};

RobotTpStrategyOperationType classifyStrategy(const QString& displayName)
{
    const QString name = displayName.trimmed();
    if (name.contains(QStringLiteral("离散")) || name.contains(QStringLiteral("Discretizer"), Qt::CaseInsensitive))
    {
        return RobotTpStrategyOperationType::Discrete;
    }
    if (name.contains(QStringLiteral("指令创建")) ||
        (name.contains(QStringLiteral("创建")) && name.contains(QStringLiteral("指令"))))
    {
        return RobotTpStrategyOperationType::Create;
    }
    if (name.contains(QStringLiteral("预显示")) || name.contains(QStringLiteral("预览")))
    {
        return RobotTpStrategyOperationType::PreDisplay;
    }
    return RobotTpStrategyOperationType::Processing;
}

QString categoryLabel(RobotTpStrategyOperationType type)
{
    switch (type)
    {
    case RobotTpStrategyOperationType::Discrete:
        return QObject::tr("离散");
    case RobotTpStrategyOperationType::Create:
        return QObject::tr("创建");
    case RobotTpStrategyOperationType::PreDisplay:
    case RobotTpStrategyOperationType::Processing:
    default:
        return QObject::tr("轨迹");
    }
}

QStringList loadStrategyNamesFromNodeWidget()
{
    QStringList names;
    const QDir dir(RobotTpStrategyParamSchema::nodeWidgetDirectory(
        RobotTpStrategyProcessCatalog::defaultResourceRoot()));
    const QFileInfoList files = dir.entryInfoList({QStringLiteral("*.csv")}, QDir::Files, QDir::Name);
    for (const QFileInfo& info : files)
    {
        names.push_back(info.completeBaseName());
    }
    return names;
}

QStringList strategiesInCategory(RobotTpStrategyOperationType category)
{
    QStringList result;
    for (const QString& name : loadStrategyNamesFromNodeWidget())
    {
        const RobotTpStrategyOperationType type = classifyStrategy(name);
        if (category == RobotTpStrategyOperationType::Processing)
        {
            // 「轨迹」包含加工类与预显示类。
            if (type == RobotTpStrategyOperationType::Processing ||
                type == RobotTpStrategyOperationType::PreDisplay)
            {
                result.push_back(name);
            }
        }
        else if (type == category)
        {
            result.push_back(name);
        }
    }
    return result;
}
} // namespace

RobotTpStrategyPropertyPanel::RobotTpStrategyPropertyPanel(QWidget* parent)
    : QWidget(parent)
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(0, 0, 0, 0);
    rootLayout->setSpacing(0);

    manager_ = new QtVariantPropertyManager(this);
    factory_ = new QtVariantEditorFactory(this);
    browser_ = new QtTreePropertyBrowser(this);
    browser_->setFactoryForManager(manager_, factory_);
    browser_->setPropertiesWithoutValueMarked(true);
    browser_->setRootIsDecorated(true);
    browser_->setMinimumHeight(320);

    connect(
        manager_,
        &QtVariantPropertyManager::valueChanged,
        this,
        &RobotTpStrategyPropertyPanel::onBrowserValueChanged);

    rootLayout->addWidget(browser_, 1);
    setupTreeInteractions();
}

RobotTpStrategyPropertyPanel::~RobotTpStrategyPropertyPanel()
{
    if (browser_ && manager_)
    {
        browser_->unsetFactoryForManager(manager_);
    }
}

void RobotTpStrategyPropertyPanel::setupTreeInteractions()
{
    tree_ = browser_->findChild<QTreeWidget*>();
    if (!tree_)
    {
        return;
    }

    tree_->setHeaderLabels({tr("属性"), tr("值")});
    tree_->setContextMenuPolicy(Qt::CustomContextMenu);
    // 禁用 QTreeWidget 内置拖放，改用自定义 mime 重排 recipe_.nodes，避免打乱 PropertyBrowser 内部映射。
    tree_->setDragEnabled(false);
    tree_->setAcceptDrops(true);
    tree_->viewport()->setAcceptDrops(true);
    tree_->setDropIndicatorShown(false);
    tree_->setDragDropMode(QAbstractItemView::DropOnly);
    tree_->viewport()->installEventFilter(this);
    tree_->installEventFilter(this);

    // 自定义插入提示线（内置 drop indicator 在自定义 QDrag 下不可靠）。
    dropIndicator_ = new TpDropInsertIndicator(tree_->viewport());

    connect(
        tree_,
        &QTreeWidget::customContextMenuRequested,
        this,
        &RobotTpStrategyPropertyPanel::onTreeContextMenuRequested);
}

QPoint RobotTpStrategyPropertyPanel::mapToViewport(const QPoint& posInWatched, QObject* watched) const
{
    if (!tree_ || !tree_->viewport())
    {
        return posInWatched;
    }
    if (watched == tree_->viewport())
    {
        return posInWatched;
    }
    if (watched == tree_)
    {
        return tree_->viewport()->mapFrom(tree_, posInWatched);
    }
    return posInWatched;
}

int RobotTpStrategyPropertyPanel::dropIndicatorY(int insertIndex) const
{
    if (!tree_)
    {
        return 0;
    }

    const int count = tree_->topLevelItemCount();
    if (count <= 0)
    {
        return 4;
    }
    if (insertIndex <= 0)
    {
        return tree_->visualItemRect(tree_->topLevelItem(0)).top();
    }
    if (insertIndex >= count)
    {
        return tree_->visualItemRect(tree_->topLevelItem(count - 1)).bottom();
    }
    return tree_->visualItemRect(tree_->topLevelItem(insertIndex)).top();
}

void RobotTpStrategyPropertyPanel::updateDropIndicator(const QPoint& viewportPos)
{
    if (!tree_ || !dropIndicator_ || !tree_->viewport())
    {
        return;
    }

    const int insertIndex = dropTargetNodeIndex(viewportPos);
    const int y = dropIndicatorY(insertIndex);
    const int width = tree_->viewport()->width();
    dropIndicator_->setGeometry(4, y - dropIndicator_->height() / 2, qMax(0, width - 8), dropIndicator_->height());
    dropIndicator_->raise();
    dropIndicator_->show();
}

void RobotTpStrategyPropertyPanel::hideDropIndicator()
{
    if (dropIndicator_)
    {
        dropIndicator_->hide();
    }
}

void RobotTpStrategyPropertyPanel::showRecipe(const RobotTpStrategyProcessRecipe& recipe)
{
    recipe_ = recipe;
    rebuildBrowser();
}

void RobotTpStrategyPropertyPanel::clearRecipe()
{
    recipe_ = {};
    rebuildBrowser();
}

void RobotTpStrategyPropertyPanel::flushAllParamsToRecipe()
{
    for (int index = 0; index < static_cast<int>(recipe_.nodes.size()); ++index)
    {
        recipe_.nodes.at(static_cast<size_t>(index)).params = collectNodeParams(index);
    }
}

void RobotTpStrategyPropertyPanel::reindexNodes()
{
    for (int index = 0; index < static_cast<int>(recipe_.nodes.size()); ++index)
    {
        recipe_.nodes.at(static_cast<size_t>(index)).index = index;
    }
    recipe_.valid = !recipe_.nodes.empty();
}

void RobotTpStrategyPropertyPanel::emitStructureChanged()
{
    reindexNodes();
    rebuildBrowser();
    Q_EMIT recipeStructureChanged(recipe_);
}

int RobotTpStrategyPropertyPanel::topLevelNodeIndexAt(const QPoint& viewportPos) const
{
    if (!tree_)
    {
        return -1;
    }
    QTreeWidgetItem* item = tree_->itemAt(viewportPos);
    if (!item)
    {
        return -1;
    }
    while (item->parent())
    {
        item = item->parent();
    }
    return tree_->indexOfTopLevelItem(item);
}

int RobotTpStrategyPropertyPanel::dropTargetNodeIndex(const QPoint& viewportPos) const
{
    if (!tree_)
    {
        return static_cast<int>(recipe_.nodes.size());
    }

    QTreeWidgetItem* item = tree_->itemAt(viewportPos);
    if (!item)
    {
        return static_cast<int>(recipe_.nodes.size());
    }
    while (item->parent())
    {
        item = item->parent();
    }

    const int index = tree_->indexOfTopLevelItem(item);
    const QRect rect = tree_->visualItemRect(item);
    if (viewportPos.y() > rect.center().y())
    {
        return index + 1;
    }
    return index;
}

void RobotTpStrategyPropertyPanel::startStrategyDrag(int fromIndex)
{
    if (fromIndex < 0 || fromIndex >= static_cast<int>(recipe_.nodes.size()) || !tree_)
    {
        return;
    }

    auto* mime = new QMimeData;
    mime->setData(QString::fromLatin1(kNodeIndexMime), QByteArray::number(fromIndex));

    auto* drag = new QDrag(tree_);
    drag->setMimeData(mime);
    drag->exec(Qt::MoveAction);
    hideDropIndicator();
}

void RobotTpStrategyPropertyPanel::moveNode(int fromIndex, int toIndex)
{
    if (fromIndex < 0 || fromIndex >= static_cast<int>(recipe_.nodes.size()))
    {
        return;
    }
    if (toIndex < 0)
    {
        toIndex = 0;
    }
    if (toIndex > static_cast<int>(recipe_.nodes.size()))
    {
        toIndex = static_cast<int>(recipe_.nodes.size());
    }
    if (toIndex == fromIndex || toIndex == fromIndex + 1)
    {
        return;
    }

    flushAllParamsToRecipe();
    RobotTpStrategyNodeSummary node = recipe_.nodes.at(static_cast<size_t>(fromIndex));
    recipe_.nodes.erase(recipe_.nodes.begin() + fromIndex);
    if (toIndex > fromIndex)
    {
        --toIndex;
    }
    recipe_.nodes.insert(recipe_.nodes.begin() + toIndex, node);
    emitStructureChanged();
}

void RobotTpStrategyPropertyPanel::deleteNode(int nodeIndex)
{
    if (nodeIndex < 0 || nodeIndex >= static_cast<int>(recipe_.nodes.size()))
    {
        return;
    }
    flushAllParamsToRecipe();
    recipe_.nodes.erase(recipe_.nodes.begin() + nodeIndex);
    emitStructureChanged();
}

void RobotTpStrategyPropertyPanel::addNode(
    const QString& displayName,
    RobotTpStrategyOperationType type)
{
    flushAllParamsToRecipe();

    RobotTpStrategyNodeSummary node;
    node.displayName = displayName;
    node.name = displayName;
    node.operationType = type;

    RobotTpStrategyParamSchema schema;
    if (schema.loadFromDisplayName(
            RobotTpStrategyProcessCatalog::defaultResourceRoot(), displayName))
    {
        node.params = schema.defaultParams();
    }

    recipe_.nodes.push_back(node);
    emitStructureChanged();
}

bool RobotTpStrategyPropertyPanel::eventFilter(QObject* watched, QEvent* event)
{
    if (!tree_ || (watched != tree_ && watched != tree_->viewport()))
    {
        return QWidget::eventFilter(watched, event);
    }

    switch (event->type())
    {
    case QEvent::MouseButtonPress:
    {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent->button() == Qt::LeftButton)
        {
            dragStartPos_ = mapToViewport(mouseEvent->pos(), watched);
            dragSourceIndex_ = topLevelNodeIndexAt(dragStartPos_);
        }
        break;
    }
    case QEvent::MouseMove:
    {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if ((mouseEvent->buttons() & Qt::LeftButton) && dragSourceIndex_ >= 0)
        {
            const QPoint viewportPos = mapToViewport(mouseEvent->pos(), watched);
            if ((viewportPos - dragStartPos_).manhattanLength() >=
                QApplication::startDragDistance())
            {
                const int fromIndex = dragSourceIndex_;
                dragSourceIndex_ = -1;
                startStrategyDrag(fromIndex);
                return true;
            }
        }
        break;
    }
    case QEvent::MouseButtonRelease:
        dragSourceIndex_ = -1;
        break;
    case QEvent::DragEnter:
    {
        auto* dragEvent = static_cast<QDragEnterEvent*>(event);
        if (dragEvent->mimeData() &&
            dragEvent->mimeData()->hasFormat(QString::fromLatin1(kNodeIndexMime)))
        {
            dragEvent->acceptProposedAction();
            updateDropIndicator(mapToViewport(dragEvent->pos(), watched));
            return true;
        }
        break;
    }
    case QEvent::DragMove:
    {
        auto* dragEvent = static_cast<QDragMoveEvent*>(event);
        if (dragEvent->mimeData() &&
            dragEvent->mimeData()->hasFormat(QString::fromLatin1(kNodeIndexMime)))
        {
            dragEvent->acceptProposedAction();
            updateDropIndicator(mapToViewport(dragEvent->pos(), watched));
            return true;
        }
        break;
    }
    case QEvent::DragLeave:
        hideDropIndicator();
        break;
    case QEvent::Drop:
    {
        auto* dropEvent = static_cast<QDropEvent*>(event);
        if (!dropEvent->mimeData() ||
            !dropEvent->mimeData()->hasFormat(QString::fromLatin1(kNodeIndexMime)))
        {
            break;
        }

        const QPoint viewportPos = mapToViewport(dropEvent->pos(), watched);
        const int fromIndex =
            dropEvent->mimeData()->data(QString::fromLatin1(kNodeIndexMime)).toInt();
        const int toIndex = dropTargetNodeIndex(viewportPos);
        hideDropIndicator();
        dropEvent->acceptProposedAction();
        moveNode(fromIndex, toIndex);
        return true;
    }
    default:
        break;
    }

    return QWidget::eventFilter(watched, event);
}

void RobotTpStrategyPropertyPanel::onTreeContextMenuRequested(const QPoint& pos)
{
    if (!tree_)
    {
        return;
    }

    const int nodeIndex = topLevelNodeIndexAt(pos);
    QMenu menu(this);

    QMenu* addMenu = menu.addMenu(tr("添加策略"));
    auto addCategory = [&](const QString& title, RobotTpStrategyOperationType category) {
        QMenu* sub = addMenu->addMenu(title);
        const QStringList names = strategiesInCategory(category);
        if (names.isEmpty())
        {
            QAction* empty = sub->addAction(tr("(无可用策略)"));
            empty->setEnabled(false);
            return;
        }
        for (const QString& name : names)
        {
            QAction* action = sub->addAction(name);
            connect(action, &QAction::triggered, this, [this, name, category]() {
                addNode(name, category == RobotTpStrategyOperationType::Processing
                                  ? classifyStrategy(name)
                                  : category);
            });
        }
    };
    addCategory(tr("离散"), RobotTpStrategyOperationType::Discrete);
    addCategory(tr("轨迹"), RobotTpStrategyOperationType::Processing);
    addCategory(tr("创建"), RobotTpStrategyOperationType::Create);

    if (nodeIndex >= 0 && nodeIndex < static_cast<int>(recipe_.nodes.size()))
    {
        menu.addSeparator();
        QAction* deleteAction = menu.addAction(
            tr("删除策略「%1」").arg(recipe_.nodes.at(static_cast<size_t>(nodeIndex)).displayName));
        connect(deleteAction, &QAction::triggered, this, [this, nodeIndex]() {
            deleteNode(nodeIndex);
        });
    }

    menu.exec(tree_->viewport()->mapToGlobal(pos));
}

QtVariantProperty* RobotTpStrategyPropertyPanel::addFieldProperty(
    QtProperty* parentGroup,
    int nodeIndex,
    const QString& key,
    const QString& label,
    const QJsonObject& params,
    int fieldType,
    double minValue,
    double maxValue,
    const QStringList& choices,
    const QString& defaultValue)
{
    QtVariantProperty* property = nullptr;
    using FieldType = RobotTpStrategyParamSchema::FieldType;
    switch (static_cast<FieldType>(fieldType))
    {
    case FieldType::Number:
    {
        property = manager_->addProperty(QVariant::Double, label);
        if (!property)
        {
            break;
        }
        property->setAttribute(QLatin1String("decimals"), 4);
        property->setAttribute(QLatin1String("minimum"), minValue);
        property->setAttribute(
            QLatin1String("maximum"),
            maxValue > minValue ? maxValue : 1.0e6);
        property->setValue(params.value(key).toDouble(defaultValue.toDouble()));
        break;
    }
    case FieldType::Boolean:
    {
        property = manager_->addProperty(QVariant::Bool, label);
        if (!property)
        {
            break;
        }
        const bool defaultBool =
            defaultValue.compare(QStringLiteral("TRUE"), Qt::CaseInsensitive) == 0;
        property->setValue(params.value(key).toBool(defaultBool));
        break;
    }
    case FieldType::Choice:
    {
        property = manager_->addProperty(QtVariantPropertyManager::enumTypeId(), label);
        if (!property)
        {
            break;
        }
        property->setAttribute(QLatin1String("enumNames"), choices);
        const QString current = params.value(key).toString(defaultValue);
        int enumIndex = choices.indexOf(current);
        if (enumIndex < 0)
        {
            enumIndex = 0;
        }
        property->setValue(enumIndex);
        break;
    }
    default:
        break;
    }

    if (!property)
    {
        return nullptr;
    }

    propertyNodeIndex_.insert(property, nodeIndex);
    propertyKey_.insert(property, key);
    parentGroup->addSubProperty(property);
    return property;
}

void RobotTpStrategyPropertyPanel::rebuildBrowser()
{
    suppressSignals_ = true;
    propertyNodeIndex_.clear();
    propertyKey_.clear();
    nodeGroupProperty_.clear();

    const QList<QtProperty*> topProperties = browser_->properties();
    for (QtProperty* property : topProperties)
    {
        browser_->removeProperty(property);
    }
    manager_->clear();

    if (!recipe_.valid || recipe_.nodes.empty())
    {
        if (tree_)
        {
            tree_->setHeaderLabels({tr("属性"), tr("值")});
        }
        suppressSignals_ = false;
        return;
    }

    const QString resourceRoot = RobotTpStrategyProcessCatalog::defaultResourceRoot();
    for (const RobotTpStrategyNodeSummary& node : recipe_.nodes)
    {
        const QString groupTitle = QStringLiteral("%1. [%2] %3")
                                       .arg(node.index + 1)
                                       .arg(categoryLabel(node.operationType))
                                       .arg(node.displayName);
        QtVariantProperty* group =
            manager_->addProperty(QtVariantPropertyManager::groupTypeId(), groupTitle);
        if (!group)
        {
            continue;
        }

        nodeGroupProperty_.insert(node.index, group);

        RobotTpStrategyParamSchema schema;
        schema.loadFromDisplayName(resourceRoot, node.displayName);
        for (const RobotTpStrategyParamSchema::Field& field : schema.fields())
        {
            if (field.type == RobotTpStrategyParamSchema::FieldType::Group ||
                field.type == RobotTpStrategyParamSchema::FieldType::Unknown)
            {
                continue;
            }

            addFieldProperty(
                group,
                node.index,
                field.key,
                field.label,
                node.params,
                static_cast<int>(field.type),
                field.minValue,
                field.maxValue,
                field.choices,
                field.defaultValue);
        }

        browser_->addProperty(group);
        // 属性组默认收起（含拖动重排 / 增删后的 rebuild）。
        if (QtBrowserItem* item = browser_->topLevelItem(group))
        {
            browser_->setExpanded(item, false);
        }
    }

    if (tree_)
    {
        tree_->setHeaderLabels({tr("属性"), tr("值")});
    }
    suppressSignals_ = false;
}

QJsonObject RobotTpStrategyPropertyPanel::collectNodeParams(int nodeIndex) const
{
    QJsonObject object;
    if (nodeIndex >= 0 && nodeIndex < static_cast<int>(recipe_.nodes.size()))
    {
        object = recipe_.nodes.at(static_cast<size_t>(nodeIndex)).params;
    }

    for (auto it = propertyKey_.constBegin(); it != propertyKey_.constEnd(); ++it)
    {
        QtProperty* property = it.key();
        if (propertyNodeIndex_.value(property, -1) != nodeIndex)
        {
            continue;
        }

        const QString key = it.value();
        const QVariant value = manager_->value(property);
        if (manager_->propertyType(property) == QtVariantPropertyManager::enumTypeId())
        {
            const QStringList names =
                manager_->attributeValue(property, QLatin1String("enumNames")).toStringList();
            const int enumIndex = value.toInt();
            if (enumIndex >= 0 && enumIndex < names.size())
            {
                object.insert(key, names.at(enumIndex));
            }
        }
        else if (value.type() == QVariant::Bool)
        {
            object.insert(key, value.toBool());
        }
        else if (value.type() == QVariant::Double || value.type() == QVariant::Int)
        {
            object.insert(key, value.toDouble());
        }
        else
        {
            object.insert(key, value.toString());
        }
    }
    return object;
}

void RobotTpStrategyPropertyPanel::onBrowserValueChanged(QtProperty* property, const QVariant& /*value*/)
{
    if (suppressSignals_ || !property)
    {
        return;
    }

    if (!propertyNodeIndex_.contains(property) || !propertyKey_.contains(property))
    {
        return;
    }

    const int nodeIndex = propertyNodeIndex_.value(property);
    if (nodeIndex < 0 || nodeIndex >= static_cast<int>(recipe_.nodes.size()))
    {
        return;
    }

    const QJsonObject params = collectNodeParams(nodeIndex);
    recipe_.nodes.at(static_cast<size_t>(nodeIndex)).params = params;
    Q_EMIT paramsChanged(nodeIndex, params);
}
