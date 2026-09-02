#ifndef _ROBOTVIEW_PROPERTY_PAGE_H_
#define _ROBOTVIEW_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "msg/RobotPropertyPayload.h"

#include <QWidget>

/// 属性停靠面板中的多态页面基类。
class ROBOTMODELVIEWER_API RobotPropertyPage : public QWidget
{
    Q_OBJECT

public:
    explicit RobotPropertyPage(QWidget* parent = nullptr);
    explicit RobotPropertyPage(const QString& pageId, const QString& defaultTitle, QWidget* parent = nullptr);
    ~RobotPropertyPage() override = default;

    const QString& pageId() const { return pageId_; }
    virtual QString title() const;
    void setTitle(const QString& title) { title_ = title; }

    virtual bool load(const RobotPropertyPayload& payload);
    virtual bool refresh(const RobotPropertyPayload& payload) { return load(payload); }
    virtual void clear();

    const RobotPropertyPayload& baselinePayload() const { return baselinePayload_; }
    void setBaselinePayload(const RobotPropertyPayload& payload);

signals:
    void committed(const RobotPropertyPayload& payload);
    void previewChanged(const RobotPropertyPayload& payload);

protected:
    bool loading_ = false;

private:
    QString pageId_;
    QString title_;
    RobotPropertyPayload baselinePayload_;
};

#endif
