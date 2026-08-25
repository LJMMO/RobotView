#include "ui/RobotProgramExportPanel.h"

#include "app/RobotAppPaths.h"
#include "export/RobotPostProcessorCatalog.h"
#include "export/RobotPythonProcessRunner.h"

#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QVBoxLayout>

RobotProgramExportPanel::RobotProgramExportPanel(QWidget* parent)
    : QWidget(parent)
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(8, 8, 8, 8);
    rootLayout->setSpacing(8);

    auto* title = new QLabel(tr("机器人程序导出"), this);
    QFont titleFont = title->font();
    titleFont.setBold(true);
    title->setFont(titleFont);
    rootLayout->addWidget(title);

    auto* formGroup = new QGroupBox(tr("导出参数"), this);
    auto* form = new QFormLayout(formGroup);

    postProcessorCombo_ = new QComboBox(formGroup);
    form->addRow(tr("后处理器"), postProcessorCombo_);

    programNameEdit_ = new QLineEdit(formGroup);
    programNameEdit_->setPlaceholderText(tr("MainProgram"));
    form->addRow(tr("程序名"), programNameEdit_);

    auto* outputRow = new QWidget(formGroup);
    auto* outputLayout = new QHBoxLayout(outputRow);
    outputLayout->setContentsMargins(0, 0, 0, 0);
    outputDirEdit_ = new QLineEdit(outputRow);
    auto* browseOutputButton = new QPushButton(tr("浏览..."), outputRow);
    outputLayout->addWidget(outputDirEdit_, 1);
    outputLayout->addWidget(browseOutputButton);
    form->addRow(tr("输出目录"), outputRow);

    auto* pythonRow = new QWidget(formGroup);
    auto* pythonLayout = new QHBoxLayout(pythonRow);
    pythonLayout->setContentsMargins(0, 0, 0, 0);
    pythonPathEdit_ = new QLineEdit(pythonRow);
    auto* browsePythonButton = new QPushButton(tr("检测"), pythonRow);
    pythonLayout->addWidget(pythonPathEdit_, 1);
    pythonLayout->addWidget(browsePythonButton);
    form->addRow(tr("Python"), pythonRow);

    rootLayout->addWidget(formGroup);

    exportButton_ = new QPushButton(tr("开始导出"), this);
    rootLayout->addWidget(exportButton_);

    logView_ = new QPlainTextEdit(this);
    logView_->setReadOnly(true);
    logView_->setPlaceholderText(tr("导出日志将显示在这里。"));
    logView_->setMinimumHeight(180);
    rootLayout->addWidget(logView_, 1);

    connect(browseOutputButton, &QPushButton::clicked, this, &RobotProgramExportPanel::onBrowseOutputDir);
    connect(browsePythonButton, &QPushButton::clicked, this, &RobotProgramExportPanel::onBrowsePython);
    connect(exportButton_, &QPushButton::clicked, this, &RobotProgramExportPanel::onExportClicked);

    outputDirEdit_->setText(QDir::homePath());
    pythonPathEdit_->setText(RobotPythonProcessRunner::resolvePythonExecutable());

    refreshPostProcessors();
}

void RobotProgramExportPanel::setArmContext(
    const QString& armId,
    const QString& armName,
    const RobotArmProgramSet& programSet,
    const RobotArmFrameSet& frameSet)
{
    armId_ = armId;
    armName_ = armName;
    programSet_ = programSet;
    frameSet_ = frameSet;

    const RobotArmProgramEntry* activeEntry = programSet_.activeEntry();
    if (activeEntry && programNameEdit_->text().trimmed().isEmpty())
    {
        programNameEdit_->setText(activeEntry->name);
    }

    RobotPostProcessorCatalog catalog;
    QString error;
    if (catalog.refresh(&error))
    {
        const QString suggested = catalog.defaultPostProcessorIdForArmName(armName);
        if (!suggested.isEmpty())
        {
            const int index = postProcessorCombo_->findData(suggested);
            if (index >= 0)
            {
                postProcessorCombo_->setCurrentIndex(index);
            }
        }
    }

    appendLog(tr("已加载机械臂「%1」的程序集。").arg(armName));
}

void RobotProgramExportPanel::refreshPostProcessors()
{
    postProcessorCombo_->clear();
    RobotPostProcessorCatalog catalog;
    QString error;
    if (!catalog.refresh(&error))
    {
        appendLog(error);
        return;
    }

    for (const RobotPostProcessorInfo& info : catalog.entries())
    {
        const QString label = info.programExtension.isEmpty()
            ? info.displayName
            : tr("%1 (.%2)").arg(info.displayName, info.programExtension);
        postProcessorCombo_->addItem(label, info.id);
    }
}

void RobotProgramExportPanel::onBrowseOutputDir()
{
    const QString dir = QFileDialog::getExistingDirectory(this, tr("选择输出目录"), outputDirEdit_->text());
    if (!dir.isEmpty())
    {
        outputDirEdit_->setText(QDir::toNativeSeparators(dir));
    }
}

void RobotProgramExportPanel::onBrowsePython()
{
    const QString python = RobotPythonProcessRunner::resolvePythonExecutable(pythonPathEdit_->text());
    if (python.isEmpty())
    {
        QMessageBox::warning(this, tr("Python"), tr("未检测到 Python，请手动选择 python.exe。"));
        const QString selected = QFileDialog::getOpenFileName(
            this,
            tr("选择 Python 解释器"),
            QString(),
            tr("Python (python.exe);;All Files (*.*)"));
        if (!selected.isEmpty())
        {
            pythonPathEdit_->setText(QDir::toNativeSeparators(selected));
        }
        return;
    }
    pythonPathEdit_->setText(QDir::toNativeSeparators(python));
}

RobotProgramExportRequest RobotProgramExportPanel::buildRequest() const
{
    RobotProgramExportRequest request;
    request.armDeviceId = armId_;
    request.armDisplayName = armName_;
    request.programSet = programSet_;
    request.frameSet = frameSet_;
    request.postProcessorId = postProcessorCombo_->currentData().toString();
    request.outputDirectory = outputDirEdit_->text().trimmed();
    request.mainProgramName = programNameEdit_->text().trimmed();
    request.options.exportActiveProgramOnly = true;
    request.options.pythonExecutable = pythonPathEdit_->text().trimmed();
    request.options.postsDirectory = RobotPostProcessorCatalog::postsDirectory();
    request.options.runnerScriptPath = RobotAppPaths::programExportRunnerScriptPath();
    return request;
}

void RobotProgramExportPanel::onExportClicked()
{
    if (armId_.isEmpty())
    {
        QMessageBox::information(this, tr("程序导出"), tr("请先在设备库中选择机械臂。"));
        return;
    }

    RobotProgramExportRequest request = buildRequest();
    if (request.postProcessorId.isEmpty())
    {
        QMessageBox::warning(this, tr("程序导出"), tr("请选择后处理器。"));
        return;
    }
    if (request.outputDirectory.isEmpty())
    {
        QMessageBox::warning(this, tr("程序导出"), tr("请选择输出目录。"));
        return;
    }

    appendLog(tr("开始导出…"));
    Q_EMIT exportRequested(request);
}

void RobotProgramExportPanel::appendLog(const QString& line)
{
    if (!logView_)
    {
        return;
    }
    logView_->appendPlainText(line);
}
