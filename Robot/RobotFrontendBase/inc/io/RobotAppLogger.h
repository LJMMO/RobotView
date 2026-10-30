#ifndef _ROBOTVIEW_APP_LOGGER_H_
#define _ROBOTVIEW_APP_LOGGER_H_
#include "RobotExport.h"

#include <QString>
#include <QList>
#include <memory>
#include <string>

class ROBOTFRONTENDBASE_API RobotLogPanelWidget;

class ROBOTFRONTENDBASE_API RobotAppLogger
{
public:
    static RobotAppLogger& instance();

    void initialize(const QList<RobotLogPanelWidget*>& panels, const QString& logDirectory);
    void shutdown();

    void trace(const QString& message);
    void debug(const QString& message);
    void info(const QString& message);
    void warn(const QString& message);
    void error(const QString& message);

    void log(int level, const QString& message);
    void clearPanel();

private:
    RobotAppLogger() = default;

    RobotLogPanelWidget* panel_ = nullptr;
    QList<RobotLogPanelWidget*> panels_;
    bool initialized_ = false;
};

#define RV_LOG_TRACE(msg) RobotAppLogger::instance().trace(msg)
#define RV_LOG_DEBUG(msg) RobotAppLogger::instance().debug(msg)
#define RV_LOG_INFO(msg)  RobotAppLogger::instance().info(msg)
#define RV_LOG_WARN(msg)  RobotAppLogger::instance().warn(msg)
#define RV_LOG_ERROR(msg) RobotAppLogger::instance().error(msg)

#endif // _ROBOTVIEW_APP_LOGGER_H_
