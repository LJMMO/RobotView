#ifndef _ROBOTVIEW_APP_SETTINGS_DIALOG_H_
#define _ROBOTVIEW_APP_SETTINGS_DIALOG_H_
#include "RobotExport.h"

#include <QDialog>

class QCheckBox;
class QDialogButtonBox;

class ROBOTFRONTENDBASE_API RobotAppSettingsDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotAppSettingsDialog(QWidget* parent = nullptr);

private slots:
    void onSceneLightingToggled(bool checked);
    void onAccepted();

private:
    void setupUi();
    void loadValues();

    QCheckBox* sceneLightingCheck_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
};

#endif // _ROBOTVIEW_APP_SETTINGS_DIALOG_H_
