#include "ui/RobotImportProgressDialog.h"

#include <QApplication>
#include <QEventLoop>
#include <QProgressDialog>
#include <QWidget>

#include <algorithm>

RobotImportProgressDialog::RobotImportProgressDialog(QWidget* parent, const QString& title)
{
    dialog_ = new QProgressDialog(parent);
    dialog_->setWindowTitle(title);
    dialog_->setLabelText(QObject::tr("准备导入…"));
    dialog_->setRange(0, 100);
    dialog_->setValue(0);
    dialog_->setMinimumDuration(0);
    dialog_->setWindowModality(Qt::ApplicationModal);
    dialog_->setCancelButton(nullptr);
    dialog_->setAutoClose(false);
    dialog_->setAutoReset(false);
    dialog_->show();
    pump();
}

RobotImportProgressDialog::~RobotImportProgressDialog()
{
    finish();
    if (dialog_)
    {
        dialog_->deleteLater();
        dialog_ = nullptr;
    }
}

void RobotImportProgressDialog::setStage(int stageIndex, int stageCount, const QString& text)
{
    if (!dialog_ || stageCount <= 0)
    {
        return;
    }
    const int clamped = std::max(0, std::min(stageIndex, stageCount));
    const int percent = static_cast<int>((100.0 * clamped) / stageCount);
    setPercent(percent, text);
}

void RobotImportProgressDialog::setPercent(int percent, const QString& text)
{
    if (!dialog_)
    {
        return;
    }
    dialog_->setLabelText(text);
    dialog_->setValue(std::max(0, std::min(100, percent)));
    pump();
}

void RobotImportProgressDialog::finish()
{
    if (!dialog_)
    {
        return;
    }
    dialog_->setValue(100);
    dialog_->hide();
    pump();
}

bool RobotImportProgressDialog::wasCanceled() const
{
    return dialog_ && dialog_->wasCanceled();
}

void RobotImportProgressDialog::pump()
{
    QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
}
