#include "ui/RobotAppSettingsDialog.h"
#include "app/RobotAppSettings.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QGroupBox>
#include <QVBoxLayout>

RobotAppSettingsDialog::RobotAppSettingsDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("设置"));
    setModal(true);
    resize(360, 180);
    setupUi();
    loadValues();
}

void RobotAppSettingsDialog::setupUi()
{
    auto* sceneGroup = new QGroupBox(tr("三维场景"), this);
    auto* sceneLayout = new QVBoxLayout(sceneGroup);

    sceneLightingCheck_ = new QCheckBox(tr("开启场景光照"));
    sceneLightingCheck_->setToolTip(tr("开启后模型使用场景光照渲染，关闭后为平面着色"));
    sceneLayout->addWidget(sceneLightingCheck_);

    buttonBox_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox_, &QDialogButtonBox::accepted, this, &RobotAppSettingsDialog::onAccepted);
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(sceneLightingCheck_, &QCheckBox::toggled, this, &RobotAppSettingsDialog::onSceneLightingToggled);

    auto* layout = new QVBoxLayout(this);
    layout->addWidget(sceneGroup);
    layout->addStretch();
    layout->addWidget(buttonBox_);
}

void RobotAppSettingsDialog::loadValues()
{
    if (!sceneLightingCheck_)
    {
        return;
    }

    sceneLightingCheck_->blockSignals(true);
    sceneLightingCheck_->setChecked(RobotAppSettings::instance().sceneLightingEnabled());
    sceneLightingCheck_->blockSignals(false);
}

void RobotAppSettingsDialog::onSceneLightingToggled(bool checked)
{
    RobotAppSettings::instance().setSceneLightingEnabled(checked);
}

void RobotAppSettingsDialog::onAccepted()
{
    accept();
}
