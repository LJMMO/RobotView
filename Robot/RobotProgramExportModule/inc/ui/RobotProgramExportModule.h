#ifndef _ROBOTPROGRAMEXPORTMODULE_MODULE_H_
#define _ROBOTPROGRAMEXPORTMODULE_MODULE_H_
#include "RobotExport.h"

#include "export/RobotProgramExportOptions.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"
#include "ui/RobotWorkspaceModule.h"

#include <QPointer>
#include <QWidget>

#include <memory>

class RobotArmDevice;

class ROBOTPROGRAMEXPORTMODULE_API RobotProgramExportModule : public QWidget, public RobotWorkspaceModule
{
    Q_OBJECT

public:
    explicit RobotProgramExportModule(QWidget* parent = nullptr);

    QString moduleId() const override;
    QString title() const override;
    QWidget* centralWidget() override;
    QList<DockSpec> docks() const override;
    void activate() override;

    void showExportDialog(QWidget* parent);

public slots:
    void setExportContext(
        const QString& armId,
        const QString& armName,
        const RobotArmProgramSet& programSet,
        const RobotArmFrameSet& frameSet,
        const std::shared_ptr<RobotArmDevice>& arm);

signals:
    void exportFinished(const RobotProgramExportResult& result);

private slots:
    void onExportRequested(const RobotProgramExportRequest& request, QWidget* messageParent);

private:
    QPointer<QWidget> centralPlaceholder_;
    QString armId_;
    QString armName_;
    RobotArmProgramSet programSet_;
    RobotArmFrameSet frameSet_;
    std::shared_ptr<RobotArmDevice> arm_;
};

#endif // _ROBOTPROGRAMEXPORTMODULE_MODULE_H_
