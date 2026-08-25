#include "ui/RobotOsgProgramToolbar.h"
#include "ui/RobotAppTheme.h"

#include <QHBoxLayout>
#include <QComboBox>
#include <QIcon>
#include <QSizePolicy>
#include <QToolButton>

namespace
{
    QString toolbarStyleSheet(const RobotAppTheme::ThemeColors& colors)
    {
        return QStringLiteral(
                   "QWidget#RobotOsgProgramToolbar {"
                   "  background-color: %1;"
                   "  border: 1px solid %2;"
                   "  border-radius: 8px;"
                   "}"
                   "QToolButton {"
                   "  background-color: %3;"
                   "  border: 1px solid %2;"
                   "  border-radius: 4px;"
                   "  padding: 4px;"
                   "  min-width: 28px;"
                   "  min-height: 28px;"
                   "}"
                   "QToolButton:hover {"
                   "  background-color: %4;"
                   "  border-color: #7baaf7;"
                   "}"
                   "QToolButton:pressed {"
                   "  background-color: #d2e3fc;"
                   "}"
                   "QToolButton:disabled {"
                   "  background-color: %3;"
                   "  opacity: 0.5;"
                   "}")
            .arg(colors.toolbarBackground,
                 colors.border,
                 colors.toolbarButtonBackground,
                 colors.menuHover);
    }

    const char* kResourcePrefix = ":/RobotView/resources/";
    const QSize kIconSize(22, 22);
}

RobotOsgProgramToolbar::RobotOsgProgramToolbar(QWidget* parent)
    : QWidget(parent)
{
    setObjectName(QStringLiteral("RobotOsgProgramToolbar"));
    setAttribute(Qt::WA_StyledBackground, true);
    applyTheme();

    auto* layout = new QHBoxLayout(this);
    layout->setContentsMargins(6, 4, 6, 4);
    layout->setSpacing(4);

    speedCombo_ = new QComboBox(this);
    speedCombo_->addItem(QStringLiteral("0.25x"), 0.25);
    speedCombo_->addItem(QStringLiteral("0.5x"), 0.5);
    speedCombo_->addItem(QStringLiteral("1x"), 1.0);
    speedCombo_->addItem(QStringLiteral("2x"), 2.0);
    speedCombo_->addItem(QStringLiteral("4x"), 4.0);
    speedCombo_->setCurrentIndex(2);
    speedCombo_->setToolTip(tr("播放倍率"));
    speedCombo_->setFixedWidth(72);
    layout->addWidget(speedCombo_);
    connect(speedCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
        Q_EMIT playbackSpeedChanged(speedCombo_->itemData(index).toDouble());
    });

    auto addButton = [this, layout](const char* iconFile, const QString& tooltip,
                                    void (RobotOsgProgramToolbar::*signal)(),
                                    QToolButton*& store) {
        auto* button = new QToolButton;
        button->setIcon(QIcon(QString::fromUtf8(kResourcePrefix) + QString::fromUtf8(iconFile)));
        button->setIconSize(kIconSize);
        button->setToolTip(tooltip);
        button->setToolButtonStyle(Qt::ToolButtonIconOnly);
        button->setAutoRaise(false);
        button->setCursor(Qt::PointingHandCursor);
        connect(button, &QToolButton::clicked, this, signal);
        layout->addWidget(button);
        store = button;
    };

    addButton("osg_program_play.svg", tr("播放程序"), &RobotOsgProgramToolbar::playRequested, playButton_);
    addButton("osg_program_pause.svg", tr("暂停"), &RobotOsgProgramToolbar::pauseRequested, pauseButton_);
    addButton("osg_program_stop.svg", tr("重置"), &RobotOsgProgramToolbar::stopRequested, stopButton_);

    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
}

void RobotOsgProgramToolbar::applyTheme()
{
    setStyleSheet(toolbarStyleSheet(RobotAppTheme::colorsFor(RobotAppTheme::currentTheme())));
}

void RobotOsgProgramToolbar::setPlaybackEnabled(bool enabled)
{
    if (speedCombo_)
    {
        speedCombo_->setEnabled(enabled);
    }
    if (playButton_)
    {
        playButton_->setEnabled(enabled);
    }
    if (pauseButton_)
    {
        pauseButton_->setEnabled(enabled);
    }
    if (stopButton_)
    {
        stopButton_->setEnabled(enabled);
    }
}

double RobotOsgProgramToolbar::playbackSpeed() const
{
    if (!speedCombo_)
    {
        return 1.0;
    }
    return speedCombo_->currentData().toDouble();
}
