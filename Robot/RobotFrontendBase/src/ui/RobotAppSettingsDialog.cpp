#include "ui/RobotAppSettingsDialog.h"
#include "app/RobotAppSettings.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QFrame>
#include <QGroupBox>
#include <QLabel>
#include <QScrollArea>
#include <QVBoxLayout>

RobotAppSettingsDialog::RobotAppSettingsDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("设置"));
    setModal(true);
    resize(420, 480);
    setupUi();
    loadValues();
}

void RobotAppSettingsDialog::setInterfaceTitles(const QStringList& titles)
{
    interfaceTitles_ = titles;
    rebuildInterfaceChecks();
}

void RobotAppSettingsDialog::setupUi()
{
    auto* sceneGroup = new QGroupBox(tr("三维场景"), this);
    auto* sceneLayout = new QVBoxLayout(sceneGroup);

    sceneLightingCheck_ = new QCheckBox(tr("开启场景光照"));
    sceneLightingCheck_->setToolTip(tr("开启后模型使用场景光照渲染，关闭后为平面着色"));
    sceneLayout->addWidget(sceneLightingCheck_);

    auto* interfaceGroup = new QGroupBox(tr("界面"), this);
    auto* interfaceOuter = new QVBoxLayout(interfaceGroup);
    auto* interfaceHint = new QLabel(
        tr("勾选的面板始终显示，并且不能在数据管理器里隐藏。未勾选的面板可以按需打开或隐藏。"),
        interfaceGroup);
    interfaceHint->setWordWrap(true);
    interfaceOuter->addWidget(interfaceHint);

    auto* scroll = new QScrollArea(interfaceGroup);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto* interfacePage = new QWidget(scroll);
    interfaceLayout_ = new QVBoxLayout(interfacePage);
    interfaceLayout_->setContentsMargins(0, 0, 0, 0);
    scroll->setWidget(interfacePage);
    scroll->setMinimumHeight(180);
    interfaceOuter->addWidget(scroll);

    buttonBox_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox_, &QDialogButtonBox::accepted, this, &RobotAppSettingsDialog::onAccepted);
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(sceneLightingCheck_, &QCheckBox::toggled, this, &RobotAppSettingsDialog::onSceneLightingToggled);

    auto* layout = new QVBoxLayout(this);
    layout->addWidget(sceneGroup);
    layout->addWidget(interfaceGroup, 1);
    layout->addWidget(buttonBox_);
}

void RobotAppSettingsDialog::rebuildInterfaceChecks()
{
    if (!interfaceLayout_)
    {
        return;
    }

    for (QCheckBox* check : interfaceChecks_)
    {
        interfaceLayout_->removeWidget(check);
        check->deleteLater();
    }
    interfaceChecks_.clear();

    const QStringList selected = RobotAppSettings::instance().alwaysVisibleDockTitles();
    QStringList titles = interfaceTitles_;
    if (titles.isEmpty())
    {
        titles = selected.isEmpty() ? RobotAppSettings::defaultAlwaysVisibleDockTitles() : selected;
    }

    for (const QString& title : titles)
    {
        auto* check = new QCheckBox(title, interfaceLayout_->parentWidget());
        check->setChecked(selected.contains(title));
        interfaceLayout_->addWidget(check);
        interfaceChecks_.push_back(check);
    }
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
    rebuildInterfaceChecks();
}

void RobotAppSettingsDialog::onSceneLightingToggled(bool checked)
{
    RobotAppSettings::instance().setSceneLightingEnabled(checked);
}

void RobotAppSettingsDialog::onAccepted()
{
    QStringList titles;
    for (QCheckBox* check : interfaceChecks_)
    {
        if (check && check->isChecked())
        {
            titles.push_back(check->text());
        }
    }
    RobotAppSettings::instance().setAlwaysVisibleDockTitles(titles);
    accept();
}
