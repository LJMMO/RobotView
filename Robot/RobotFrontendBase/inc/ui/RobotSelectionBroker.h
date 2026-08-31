#ifndef _ROBOTFRONTENDBASE_SELECTION_BROKER_H_
#define _ROBOTFRONTENDBASE_SELECTION_BROKER_H_

#include "RobotExport.h"

#include "ui/RobotPropertySelection.h"

#include <QObject>

/// 跨模块属性选中总线：选中来源发布 Selection，属性宿主订阅并展示。
class ROBOTFRONTENDBASE_API RobotSelectionBroker : public QObject
{
    Q_OBJECT

public:
    explicit RobotSelectionBroker(QObject* parent = nullptr);

public slots:
    void publish(const RobotPropertySelection& selection);

signals:
    void selectionRequested(const RobotPropertySelection& selection);
};

#endif
