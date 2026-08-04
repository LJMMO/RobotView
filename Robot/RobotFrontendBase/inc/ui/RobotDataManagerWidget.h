#ifndef _ROBOTVIEW_DATA_MANAGER_WIDGET_H_
#define _ROBOTVIEW_DATA_MANAGER_WIDGET_H_
#include "RobotExport.h"

#include <QWidget>

class QTreeWidget;
class QTreeWidgetItem;
class ROBOTFRONTENDBASE_API RobotDataManager;
struct ROBOTFRONTENDBASE_API RobotDataObject;

class ROBOTFRONTENDBASE_API RobotDataManagerWidget : public QWidget
{
    Q_OBJECT

public:
    explicit RobotDataManagerWidget(QWidget* parent = nullptr);

    void setDataManager(RobotDataManager* manager);
    void selectObject(const QString& objectId);
    void clearSelection();

signals:
    void sceneObjectActivated(const QString& objectId);
    void sceneObjectDeleteRequested(const QString& objectId);
    void deviceObjectActivated(const QString& objectId);
    void deviceObjectDeleteRequested(const QString& objectId);
    void clearSceneRequested();

private slots:
    void rebuildTree();
    void onCurrentItemChanged();
    void onCustomContextMenuRequested(const QPoint& position);

private:
    void addObjectRecursive(QTreeWidgetItem* parentItem, const RobotDataObject& object);
    bool isSceneObject(const RobotDataObject& object) const;
    bool isDeletableSceneObject(const RobotDataObject& object) const;
    bool isDeviceObject(const RobotDataObject& object) const;

    RobotDataManager* dataManager_ = nullptr;
    QTreeWidget* treeWidget_ = nullptr;
    QString selectedObjectId_;
};

#endif // _ROBOTVIEW_DATA_MANAGER_WIDGET_H_
