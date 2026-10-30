#ifndef _ROBOTPOINTCLOUDPROCESSING_MODULE_H_
#define _ROBOTPOINTCLOUDPROCESSING_MODULE_H_
#include "RobotExport.h"

#include "ui/RobotWorkspaceModule.h"

#include <QPointer>
#include <QWidget>

#include <memory>

class ROBOTBACKEND_API RobotDataManager;
class ROBOTPCL_API RobotPointCloudModel;
class RobotPointCloudMatchPanel;
class RobotPointCloudFilterPanel;
class RobotPointCloudSegmentPanel;
class QTabWidget;

class ROBOTPOINTCLOUDPROCESSING_API RobotPointCloudProcessingModule
    : public QWidget
    , public RobotWorkspaceModule
{
    Q_OBJECT

public:
    explicit RobotPointCloudProcessingModule(QWidget* parent = nullptr);

    QString moduleId() const override;
    QString title() const override;
    QWidget* centralWidget() override;
    QList<DockSpec> docks() const override;
    void setDataManager(RobotDataManager* manager) override;
    void setMessageBus(RobotMessageBus* bus) override;
    void activate() override;

signals:
    void processedCloudReady(const std::shared_ptr<RobotPointCloudModel>& model);

private:
    RobotDataManager* dataManager_ = nullptr;
    QPointer<QWidget> centralPlaceholder_;
    QPointer<QWidget> dockRoot_;
    QPointer<QTabWidget> tabs_;
    QPointer<RobotPointCloudMatchPanel> matchPanel_;
    QPointer<RobotPointCloudFilterPanel> filterPanel_;
    QPointer<RobotPointCloudSegmentPanel> segmentPanel_;
};

#endif // _ROBOTPOINTCLOUDPROCESSING_MODULE_H_
