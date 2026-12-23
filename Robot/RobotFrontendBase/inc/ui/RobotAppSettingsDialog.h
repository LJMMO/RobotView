#ifndef _ROBOTVIEW_APP_SETTINGS_DIALOG_H_
#define _ROBOTVIEW_APP_SETTINGS_DIALOG_H_
#include "RobotExport.h"

#include <QDialog>
#include <QList>
#include <QStringList>

class QCheckBox;
class QDialogButtonBox;
class QVBoxLayout;

class ROBOTFRONTENDBASE_API RobotAppSettingsDialog : public QDialog
{
    Q_OBJECT

public:
    explicit RobotAppSettingsDialog(QWidget* parent = nullptr);

    void setInterfaceTitles(const QStringList& titles);

private slots:
    void onSceneLightingToggled(bool checked);
    void onAccepted();

private:
    void setupUi();
    void loadValues();
    void rebuildInterfaceChecks();

    QCheckBox* sceneLightingCheck_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QVBoxLayout* interfaceLayout_ = nullptr;
    QStringList interfaceTitles_;
    QList<QCheckBox*> interfaceChecks_;
};

#endif // _ROBOTVIEW_APP_SETTINGS_DIALOG_H_
