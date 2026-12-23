#ifndef _ROBOTVIEW_APP_SETTINGS_H_
#define _ROBOTVIEW_APP_SETTINGS_H_
#include "RobotExport.h"

#include <QObject>
#include <QStringList>

class ROBOTBACKEND_API RobotAppSettings : public QObject
{
    Q_OBJECT

public:
    static RobotAppSettings& instance();

    bool sceneLightingEnabled() const;
    QStringList alwaysVisibleDockTitles() const;
    static QStringList defaultAlwaysVisibleDockTitles();

    void load();
    void setSceneLightingEnabled(bool enabled);
    void setAlwaysVisibleDockTitles(const QStringList& titles);

signals:
    void sceneLightingEnabledChanged(bool enabled);
    void alwaysVisibleDockTitlesChanged();

private:
    explicit RobotAppSettings(QObject* parent = nullptr);

    bool sceneLightingEnabled_ = true;
    QStringList alwaysVisibleDockTitles_;
};

#endif // _ROBOTVIEW_APP_SETTINGS_H_
