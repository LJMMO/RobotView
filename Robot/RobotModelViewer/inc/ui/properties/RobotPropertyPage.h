#ifndef _ROBOTVIEW_PROPERTY_PAGE_H_
#define _ROBOTVIEW_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include <QWidget>

/// 属性停靠面板中的多态页面基类：不同类型对象显示不同字段集合。
class ROBOTMODELVIEWER_API RobotPropertyPage : public QWidget
{
    Q_OBJECT

public:
    explicit RobotPropertyPage(QWidget* parent = nullptr);
    ~RobotPropertyPage() override = default;

    virtual QString title() const = 0;
    virtual void clear() {}
};

#endif // _ROBOTVIEW_PROPERTY_PAGE_H_
