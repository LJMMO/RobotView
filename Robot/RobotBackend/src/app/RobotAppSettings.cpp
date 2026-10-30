#include "app/RobotAppSettings.h"

#include <QSettings>

namespace
{
    constexpr const char* kSettingsOrg = "Robot";
    constexpr const char* kSettingsApp = "RobotView";
    constexpr const char* kSceneLightingKey = "scene/lightingEnabled";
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

void RobotAppSettings::load()
{
    QSettings settings(kSettingsOrg, kSettingsApp);
    sceneLightingEnabled_ = settings.value(kSceneLightingKey, true).toBool();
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
