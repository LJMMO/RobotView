#ifndef _ROBOTPROGRAMEXPORTMODULE_PANEL_H_
#define _ROBOTPROGRAMEXPORTMODULE_PANEL_H_
#include "RobotExport.h"

#include "export/RobotProgramExportOptions.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"

#include <QWidget>

class QComboBox;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;

class ROBOTPROGRAMEXPORTMODULE_API RobotProgramExportPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotProgramExportPanel(QWidget* parent = nullptr);

    void setArmContext(
        const QString& armId,
        const QString& armName,
        const RobotArmProgramSet& programSet,
        const RobotArmFrameSet& frameSet = RobotArmFrameSet::createDefault());
    void refreshPostProcessors();
    void appendLog(const QString& line);

signals:
    void exportRequested(const RobotProgramExportRequest& request);

private slots:
    void onBrowseOutputDir();
    void onBrowsePython();
    void onExportClicked();

private:
    RobotProgramExportRequest buildRequest() const;

    QString armId_;
    QString armName_;
    RobotArmProgramSet programSet_;
    RobotArmFrameSet frameSet_;

    QComboBox* postProcessorCombo_ = nullptr;
    QLineEdit* programNameEdit_ = nullptr;
    QLineEdit* outputDirEdit_ = nullptr;
    QLineEdit* pythonPathEdit_ = nullptr;
    QPushButton* exportButton_ = nullptr;
    QPlainTextEdit* logView_ = nullptr;
};

#endif // _ROBOTPROGRAMEXPORTMODULE_PANEL_H_
