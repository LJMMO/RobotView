#ifndef _ROBOTVIEW_LOG_PANEL_WIDGET_H_
#define _ROBOTVIEW_LOG_PANEL_WIDGET_H_
#include "RobotExport.h"

#include <QString>
#include <QWidget>

class QComboBox;
class QLabel;
class QPlainTextEdit;
class QPushButton;

class ROBOTFRONTENDBASE_API RobotLogPanelWidget : public QWidget
{
    Q_OBJECT

public:
    explicit RobotLogPanelWidget(QWidget* parent = nullptr);

    void applyTheme();

public slots:
    void appendLog(const QString& text, int level);
    void clearLogs();

private:
    void setupUi();
    QString colorForLevel(int level) const;
    bool shouldDisplay(int level) const;

    QPlainTextEdit* logView_ = nullptr;
    QComboBox* levelFilter_ = nullptr;
    QLabel* levelFilterLabel_ = nullptr;
    int maxLines_ = 2000;
};

#endif // _ROBOTVIEW_LOG_PANEL_WIDGET_H_
