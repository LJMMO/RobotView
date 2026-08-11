#ifndef _ROBOTFRONTENDBASE_IMPORT_PROGRESS_DIALOG_H_
#define _ROBOTFRONTENDBASE_IMPORT_PROGRESS_DIALOG_H_
#include "RobotExport.h"

#include <QString>

class QWidget;
class QProgressDialog;

// 导入流程用的进度对话框：按阶段或百分比更新，并泵送事件以便界面刷新。
class ROBOTFRONTENDBASE_API RobotImportProgressDialog
{
public:
    explicit RobotImportProgressDialog(QWidget* parent, const QString& title);
    ~RobotImportProgressDialog();

    RobotImportProgressDialog(const RobotImportProgressDialog&) = delete;
    RobotImportProgressDialog& operator=(const RobotImportProgressDialog&) = delete;

    void setStage(int stageIndex, int stageCount, const QString& text);
    void setPercent(int percent, const QString& text);
    void finish();
    bool wasCanceled() const;

private:
    void pump();

    QProgressDialog* dialog_ = nullptr;
};

#endif // _ROBOTFRONTENDBASE_IMPORT_PROGRESS_DIALOG_H_
