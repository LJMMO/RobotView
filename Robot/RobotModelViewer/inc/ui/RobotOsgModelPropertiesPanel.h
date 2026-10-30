#ifndef _ROBOTVIEW_OSG_MODEL_PROPERTIES_PANEL_H_
#define _ROBOTVIEW_OSG_MODEL_PROPERTIES_PANEL_H_
#include "RobotExport.h"

#include "msg/RobotPropertyPayload.h"

#include <QHash>
#include <QWidget>

class QLabel;
class QStackedWidget;
class RobotPropertyPage;

/// 左侧「属性」停靠面板宿主：懒加载页面、统一选中与信号出口。
class ROBOTMODELVIEWER_API RobotOsgModelPropertiesPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotOsgModelPropertiesPanel(QWidget* parent = nullptr);

public slots:
    void showSelection(const RobotPropertyPayload& payload);
    void updateSelection(const RobotPropertyPayload& payload);
    void clearSelection();
    void applyPropertyMutation(const RobotPropertyPayload& payload);

    void applyTheme();
    RobotPropertyPage* pageForId(const QString& pageId) const;

signals:
    void propertyCommitted(const RobotPropertyPayload& payload);
    void propertyPreviewChanged(const RobotPropertyPayload& payload);

private:
    RobotPropertyPage* ensurePage(const QString& pageId);
    void activatePage(RobotPropertyPage* page);

    QLabel* titleLabel_ = nullptr;
    QStackedWidget* pageStack_ = nullptr;
    QHash<QString, RobotPropertyPage*> pageCache_;
};

#endif
