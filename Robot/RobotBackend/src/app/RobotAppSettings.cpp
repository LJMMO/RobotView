#include "app/RobotAppSettings.h"

#include <QSettings>

namespace
{
    constexpr const char* kSettingsOrg = "Robot";
    constexpr const char* kSettingsApp = "RobotView";
    constexpr const char* kSceneLightingKey = "scene/lightingEnabled";
    constexpr const char* kAlwaysVisibleDocksKey = "ui/alwaysVisibleDockTitles";
}

QStringList RobotAppSettings::defaultAlwaysVisibleDockTitles()
{
    return {
        QStringLiteral("属性"),
        QStringLiteral("设备库"),
        QStringLiteral("数据管理器"),
    };
}

RobotAppSettings& RobotAppSettings::instance()
{
    static RobotAppSettings settings;
    return settings;
}

RobotAppSettings::RobotAppSettings(QObject* parent)
    : QObject(parent)
{
}

bool RobotAppSettings::sceneLightingEnabled() const
{
    return sceneLightingEnabled_;
}

QStringList RobotAppSettings::alwaysVisibleDockTitles() const
{
    return alwaysVisibleDockTitles_;
}

void RobotAppSettings::load()
{
    QSettings settings(kSettingsOrg, kSettingsApp);
    sceneLightingEnabled_ = settings.value(kSceneLightingKey, true).toBool();
    if (settings.contains(kAlwaysVisibleDocksKey))
    {
        alwaysVisibleDockTitles_ = settings.value(kAlwaysVisibleDocksKey).toStringList();
    }
    else
    {
        alwaysVisibleDockTitles_ = defaultAlwaysVisibleDockTitles();
    }
}

void RobotAppSettings::setSceneLightingEnabled(bool enabled)
{
    if (sceneLightingEnabled_ == enabled)
    {
        return;
    }

    sceneLightingEnabled_ = enabled;

    QSettings settings(kSettingsOrg, kSettingsApp);
    settings.setValue(kSceneLightingKey, enabled);

    Q_EMIT sceneLightingEnabledChanged(enabled);
}

void RobotAppSettings::setAlwaysVisibleDockTitles(const QStringList& titles)
{
    if (alwaysVisibleDockTitles_ == titles)
    {
        return;
    }

    alwaysVisibleDockTitles_ = titles;

    QSettings settings(kSettingsOrg, kSettingsApp);
    settings.setValue(kAlwaysVisibleDocksKey, titles);

    Q_EMIT alwaysVisibleDockTitlesChanged();
}
