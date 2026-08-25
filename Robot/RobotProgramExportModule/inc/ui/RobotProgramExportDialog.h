#ifndef _ROBOTPROGRAMEXPORTMODULE_DIALOG_H_
#define _ROBOTPROGRAMEXPORTMODULE_DIALOG_H_
#include "RobotExport.h"

#include "export/RobotProgramExportOptions.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"

#include <QDialog>

class RobotProgramExportPanel;

class ROBOTPROGRAMEXPORTMODULE_API RobotProgramExportDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotProgramExportDialog(QWidget* parent = nullptr);

    RobotProgramExportPanel* panel() const { return panel_; }

    void setArmContext(
        const QString& armId,
        const QString& armName,
        const RobotArmProgramSet& programSet,
        const RobotArmFrameSet& frameSet = RobotArmFrameSet::createDefault());

signals:
    void exportRequested(const RobotProgramExportRequest& request);

private:
    RobotProgramExportPanel* panel_ = nullptr;
};

#endif // _ROBOTPROGRAMEXPORTMODULE_DIALOG_H_
