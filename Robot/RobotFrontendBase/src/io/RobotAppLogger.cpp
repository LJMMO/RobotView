#include "io/RobotAppLogger.h"

#include "ui/RobotLogPanelWidget.h"

#include <QCoreApplication>
#include <QDir>
#include <QMetaObject>

#include <mutex>
#include <spdlog/sinks/base_sink.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/spdlog.h>

namespace
{
    class QtLogSink final : public spdlog::sinks::base_sink<std::mutex>
    {
    public:
        explicit QtLogSink(const QList<RobotLogPanelWidget*>& panels)
            : panels_(panels)
        {
        }

    protected:
        void sink_it_(const spdlog::details::log_msg& msg) override
        {
            if (panels_.isEmpty())
            {
                return;
            }

            spdlog::memory_buf_t formatted;
            formatter_->format(msg, formatted);
            const QString text = QString::fromUtf8(formatted.data(), static_cast<int>(formatted.size())).trimmed();
            const int level = static_cast<int>(msg.level);

            for (RobotLogPanelWidget* panel : panels_)
            {
                if (!panel)
                {
                    continue;
                }

                QMetaObject::invokeMethod(
                    panel,
                    "appendLog",
                    Qt::QueuedConnection,
                    Q_ARG(QString, text),
                    Q_ARG(int, level));
            }
        }

        void flush_() override
        {
        }

    private:
        QList<RobotLogPanelWidget*> panels_;
    };

    std::string toUtf8(const QString& text)
    {
        return text.toUtf8().constData();
    }
}

RobotAppLogger& RobotAppLogger::instance()
{
    static RobotAppLogger logger;
    return logger;
}

void RobotAppLogger::initialize(const QList<RobotLogPanelWidget*>& panels, const QString& logDirectory)
{
    if (initialized_ || panels.isEmpty())
    {
        return;
    }

    panels_ = panels;
    panel_ = panels_.first();

    QDir dir(logDirectory);
    if (!dir.exists())
    {
        dir.mkpath(QStringLiteral("."));
    }

    const QString logFilePath = dir.filePath(QStringLiteral("robotview.log"));

    try
    {
        std::vector<spdlog::sink_ptr> sinks;
        sinks.push_back(std::make_shared<QtLogSink>(panels_));
        sinks.push_back(std::make_shared<spdlog::sinks::basic_file_sink_mt>(toUtf8(logFilePath), true));

        auto logger = std::make_shared<spdlog::logger>("robotview", sinks.begin(), sinks.end());
        logger->set_level(spdlog::level::trace);
        logger->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] %v");
        spdlog::set_default_logger(logger);
        spdlog::flush_on(spdlog::level::warn);

        initialized_ = true;
        info(QStringLiteral("日志系统已初始化，文件: %1").arg(logFilePath));
    }
    catch (const spdlog::spdlog_ex& ex)
    {
        for (RobotLogPanelWidget* logPanel : panels_)
        {
            if (logPanel)
            {
                logPanel->appendLog(QStringLiteral("日志初始化失败: %1").arg(QString::fromUtf8(ex.what())), 4);
            }
        }
    }
}

void RobotAppLogger::shutdown()
{
    if (!initialized_)
    {
        return;
    }

    info(QStringLiteral("日志系统关闭。"));
    spdlog::shutdown();
    initialized_ = false;
    panel_ = nullptr;
    panels_.clear();
}

void RobotAppLogger::trace(const QString& message)
{
    log(0, message);
}

void RobotAppLogger::debug(const QString& message)
{
    log(1, message);
}

void RobotAppLogger::info(const QString& message)
{
    log(2, message);
}

void RobotAppLogger::warn(const QString& message)
{
    log(3, message);
}

void RobotAppLogger::error(const QString& message)
{
    log(4, message);
}

void RobotAppLogger::clearPanel()
{
    for (RobotLogPanelWidget* panel : panels_)
    {
        if (panel)
        {
            panel->clearLogs();
        }
    }
}

void RobotAppLogger::log(int level, const QString& message)
{
    if (!initialized_)
    {
        return;
    }

    const std::string text = toUtf8(message);
    switch (level)
    {
    case 0:
        spdlog::trace(text);
        break;
    case 1:
        spdlog::debug(text);
        break;
    case 2:
        spdlog::info(text);
        break;
    case 3:
        spdlog::warn(text);
        break;
    default:
        spdlog::error(text);
        break;
    }
}
