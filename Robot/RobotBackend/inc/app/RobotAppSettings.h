#ifndef _ROBOTVIEW_APP_SETTINGS_H_
#define _ROBOTVIEW_APP_SETTINGS_H_
#include "RobotExport.h"

#include <QObject>

class ROBOTBACKEND_API RobotAppSettings : public QObject
{
    Q_OBJECT

public:
    static RobotAppSettings& instance();

    bool sceneLightingEnabled() const;
    void load();
    void setSceneLightingEnabled(bool enabled);

signals:
    void sceneLightingEnabledChanged(bool enabled);

private:
    explicit RobotAppSettings(QObject* parent = nullptr);

    bool sceneLightingEnabled_ = true;
};

#endif // _ROBOTVIEW_APP_SETTINGS_H_
