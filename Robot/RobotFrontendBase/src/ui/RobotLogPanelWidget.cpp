#include "ui/RobotLogPanelWidget.h"
#include "ui/RobotAppTheme.h"

#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTextCursor>
#include <QVBoxLayout>

namespace
{
    constexpr int kLevelTrace = 0;
    constexpr int kLevelDebug = 1;
    constexpr int kLevelInfo = 2;
    constexpr int kLevelWarn = 3;
    constexpr int kLevelError = 4;
}

RobotLogPanelWidget::RobotLogPanelWidget(QWidget* parent)
    : QWidget(parent)
{
    setupUi();
}

void RobotLogPanelWidget::setupUi()
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(0, 0, 0, 0);
    rootLayout->setSpacing(6);

    auto* toolbarLayout = new QHBoxLayout;
    levelFilterLabel_ = new QLabel(tr("级别过滤:"));
    toolbarLayout->addWidget(levelFilterLabel_);
    levelFilter_ = new QComboBox;
    levelFilter_->addItem(tr("全部"), -1);
    levelFilter_->addItem(tr("信息及以上"), kLevelInfo);
    levelFilter_->addItem(tr("警告及以上"), kLevelWarn);
    levelFilter_->addItem(tr("仅错误"), kLevelError);
    toolbarLayout->addWidget(levelFilter_);
    toolbarLayout->addStretch();

    auto* clearButton = new QPushButton(tr("清空日志"));
    toolbarLayout->addWidget(clearButton);
    rootLayout->addLayout(toolbarLayout);

    logView_ = new QPlainTextEdit;
    logView_->setReadOnly(true);
    logView_->setMaximumBlockCount(maxLines_);
    applyTheme();
    logView_->setPlaceholderText(tr("运行日志将显示在这里..."));
    rootLayout->addWidget(logView_, 1);

    connect(clearButton, &QPushButton::clicked, this, &RobotLogPanelWidget::clearLogs);
}

void RobotLogPanelWidget::applyTheme()
{
    if (!logView_)
    {
        return;
    }

    const RobotAppTheme::ThemeColors colors = RobotAppTheme::colorsFor(RobotAppTheme::currentTheme());
    if (levelFilterLabel_)
    {
        levelFilterLabel_->setStyleSheet(
            QStringLiteral("color: %1; background: transparent;").arg(colors.mutedText));
    }
    logView_->setStyleSheet(
        QStringLiteral(
            "QPlainTextEdit {"
            "  background: %1;"
            "  color: %2;"
            "  border: 1px solid %3;"
            "  border-radius: 4px;"
            "  padding: 6px;"
            "  font-family: Consolas, 'Courier New', monospace;"
            "  font-size: 12px;"
            "}")
            .arg(colors.inputBackground, colors.primaryText, colors.border));
}

QString RobotLogPanelWidget::colorForLevel(int level) const
{
    switch (level)
    {
    case kLevelTrace:
    case kLevelDebug:
        return "#5f6368";
    case kLevelInfo:
        return "#1a73e8";
    case kLevelWarn:
        return "#e37400";
    case kLevelError:
    default:
        return "#d93025";
    }
}

bool RobotLogPanelWidget::shouldDisplay(int level) const
{
    const int filterLevel = levelFilter_->currentData().toInt();
    if (filterLevel < 0)
    {
        return true;
    }
    return level >= filterLevel;
}

void RobotLogPanelWidget::appendLog(const QString& text, int level)
{
    if (!logView_ || text.isEmpty() || !shouldDisplay(level))
    {
        return;
    }

    const QString html = QString("<span style=\"color:%1;\">%2</span>")
                             .arg(colorForLevel(level), text.toHtmlEscaped());

    logView_->appendHtml(html);
    logView_->moveCursor(QTextCursor::End);
}

void RobotLogPanelWidget::clearLogs()
{
    if (logView_)
    {
        logView_->clear();
    }
}
