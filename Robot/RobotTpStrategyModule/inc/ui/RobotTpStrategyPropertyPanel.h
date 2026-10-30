#ifndef _ROBOTTPSTRATEGYMODULE_PROPERTY_PANEL_H_
#define _ROBOTTPSTRATEGYMODULE_PROPERTY_PANEL_H_
#include "RobotExport.h"

#include "planning/RobotTpStrategyTypes.h"

#include <QEvent>
#include <QHash>
#include <QJsonObject>
#include <QPoint>
#include <QWidget>

class QWidget;
class QTreeWidget;
class QtProperty;
class QtTreePropertyBrowser;
class QtVariantProperty;
class QtVariantPropertyManager;
class QtVariantEditorFactory;

/// QtPropertyBrowser 形式展示工艺管道：分组顺序 = 策略执行顺序。
/// 支持策略组拖拽重排、右键删除/添加（离散 / 轨迹 / 创建）。
class ROBOTTPSTRATEGYMODULE_API RobotTpStrategyPropertyPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotTpStrategyPropertyPanel(QWidget* parent = nullptr);
    ~RobotTpStrategyPropertyPanel() override;

    void showRecipe(const RobotTpStrategyProcessRecipe& recipe);
    void clearRecipe();

signals:
    void paramsChanged(int nodeIndex, const QJsonObject& params);
    /// 节点增删或重排后发出，父面板同步 currentRecipe_。
    void recipeStructureChanged(const RobotTpStrategyProcessRecipe& recipe);

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private slots:
    void onBrowserValueChanged(QtProperty* property, const QVariant& value);
    void onTreeContextMenuRequested(const QPoint& pos);

private:
    void setupTreeInteractions();
    void rebuildBrowser();
    void flushAllParamsToRecipe();
    void reindexNodes();
    void emitStructureChanged();
    void moveNode(int fromIndex, int toIndex);
    void deleteNode(int nodeIndex);
    void addNode(const QString& displayName, RobotTpStrategyOperationType type);
    int topLevelNodeIndexAt(const QPoint& viewportPos) const;
    int dropTargetNodeIndex(const QPoint& viewportPos) const;
    QPoint mapToViewport(const QPoint& posInWatched, QObject* watched) const;
    int dropIndicatorY(int insertIndex) const;
    void updateDropIndicator(const QPoint& viewportPos);
    void hideDropIndicator();
    void startStrategyDrag(int fromIndex);
    QJsonObject collectNodeParams(int nodeIndex) const;
    QtVariantProperty* addFieldProperty(
        QtProperty* parentGroup,
        int nodeIndex,
        const QString& key,
        const QString& label,
        const QJsonObject& params,
        int fieldType,
        double minValue,
        double maxValue,
        const QStringList& choices,
        const QString& defaultValue);

    RobotTpStrategyProcessRecipe recipe_;
    QtTreePropertyBrowser* browser_ = nullptr;
    QtVariantPropertyManager* manager_ = nullptr;
    QtVariantEditorFactory* factory_ = nullptr;
    QTreeWidget* tree_ = nullptr;
    QHash<QtProperty*, int> propertyNodeIndex_;
    QHash<QtProperty*, QString> propertyKey_;
    QHash<int, QtProperty*> nodeGroupProperty_;
    bool suppressSignals_ = false;
    QPoint dragStartPos_;
    int dragSourceIndex_ = -1;
    QWidget* dropIndicator_ = nullptr;
};

#endif // _ROBOTTPSTRATEGYMODULE_PROPERTY_PANEL_H_
