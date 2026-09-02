#include "ui/RobotProgramExportModule.h"
#include "ui/RobotProgramExportDialog.h"
#include "ui/RobotProgramExportPanel.h"

#include "device/RobotArmDevice.h"
#include "export/RobotProgramExportService.h"
#include "events/RobotDataEvents.h"
#include "msg/RobotMessageBus.h"
#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"

#include <QApplication>
#include <QLabel>
#include <QMessageBox>
#include <QVBoxLayout>

RobotProgramExportModule::RobotProgramExportModule(QWidget* parent)
    : QWidget(parent)
{
    centralPlaceholder_ = new QWidget(this);
    auto* centralLayout = new QVBoxLayout(centralPlaceholder_);
    centralLayout->addWidget(new QLabel(tr("请通过机械臂属性中的「导出程序…」打开导出对话框。"), centralPlaceholder_));
    centralLayout->addStretch(1);
}

QString RobotProgramExportModule::moduleId() const
{
    return QStringLiteral("programExport");
}

QString RobotProgramExportModule::title() const
{
    return tr("程序导出");
}

QWidget* RobotProgramExportModule::centralWidget()
{
    return centralPlaceholder_;
}

QList<RobotWorkspaceModule::DockSpec> RobotProgramExportModule::docks() const
{
    return {};
}

void RobotProgramExportModule::activate()
{
    RobotWorkspaceModule::activate();
}

void RobotProgramExportModule::setMessageBus(RobotMessageBus* bus)
{
    RobotWorkspaceModule::setMessageBus(bus);
    bindExportCommand();
}

void RobotProgramExportModule::setExportHostWindow(QWidget* hostWindow)
{
    exportHostWindow_ = hostWindow;
}

void RobotProgramExportModule::setExportProviders(
    std::function<std::shared_ptr<RobotArmDevice>(const QString& armId)> armDevice,
    std::function<RobotArmProgramSet()> programSet,
    std::function<RobotArmFrameSet()> frameSet)
{
    armDeviceProvider_ = std::move(armDevice);
    programSetProvider_ = std::move(programSet);
    frameSetProvider_ = std::move(frameSet);
}

void RobotProgramExportModule::bindExportCommand()
{
    RobotMessageBus* bus = messageBus();
    if (!bus || messageBusBound_)
    {
        return;
    }
    messageBusBound_ = true;

    bus->subscribeTyped<RobotCommandExportProgramRequest>(
        RobotMessageTopics::CommandExportProgramRequest(),
        [this](const RobotCommandExportProgramRequest& request) {
            if (!armDeviceProvider_ || !programSetProvider_ || !frameSetProvider_)
            {
                return;
            }
            const std::shared_ptr<RobotArmDevice> arm = armDeviceProvider_(request.armId);
            if (!arm)
            {
                return;
            }
            setExportContext(
                arm->id(),
                arm->name(),
                programSetProvider_(),
                frameSetProvider_(),
                arm);
            showExportDialog(exportHostWindow_);
        });
}

void RobotProgramExportModule::setExportContext(
    const QString& armId,
    const QString& armName,
    const RobotArmProgramSet& programSet,
    const RobotArmFrameSet& frameSet,
    const std::shared_ptr<RobotArmDevice>& arm)
{
    armId_ = armId;
    armName_ = armName;
    programSet_ = programSet;
    frameSet_ = frameSet;
    arm_ = arm;
}

void RobotProgramExportModule::showExportDialog(QWidget* parent)
{
    auto* dialog = new RobotProgramExportDialog(parent);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setArmContext(armId_, armName_, programSet_, frameSet_);
    if (RobotProgramExportPanel* panel = dialog->panel())
    {
        panel->refreshPostProcessors();
    }

    connect(dialog, &RobotProgramExportDialog::exportRequested, this, [this, dialog](const RobotProgramExportRequest& request) {
        onExportRequested(request, dialog);
    });

    dialog->show();
    dialog->raise();
    dialog->activateWindow();
}

void RobotProgramExportModule::onExportRequested(const RobotProgramExportRequest& request, QWidget* messageParent)
{
    RobotProgramExportRequest fullRequest = request;
    fullRequest.arm = arm_;

    QApplication::setOverrideCursor(Qt::WaitCursor);
    RobotProgramExportService service;
    const RobotProgramExportResult result = service.exportProgram(fullRequest);
    QApplication::restoreOverrideCursor();

    QWidget* parentWidget = messageParent ? messageParent : this;
    if (auto* dialog = qobject_cast<RobotProgramExportDialog*>(messageParent))
    {
        if (RobotProgramExportPanel* panel = dialog->panel())
        {
            if (!result.logText.isEmpty())
            {
                panel->appendLog(result.logText);
            }
        }
    }

    if (!result.success)
    {
        QMessageBox::warning(
            parentWidget,
            tr("导出失败"),
            result.errorMessage.isEmpty() ? tr("未知错误") : result.errorMessage);
        Q_EMIT exportFinished(result);
        return;
    }

    QString message = tr("已成功导出 %1 个文件：").arg(result.outputFiles.size());
    for (const QString& filePath : result.outputFiles)
    {
        message += QStringLiteral("\n") + filePath;
    }
    QMessageBox::information(parentWidget, tr("导出完成"), message);
    Q_EMIT exportFinished(result);
}
