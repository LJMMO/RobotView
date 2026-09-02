#include "ui/RobotOsgViewToolbar.h"
#include "ui/RobotAppTheme.h"

#include <QHBoxLayout>
#include <QIcon>
#include <QSizePolicy>
#include <QToolButton>

namespace
{
    QString toolbarStyleSheet(const RobotAppTheme::ThemeColors& colors)
    {
        return QStringLiteral(
                   "QWidget#RobotOsgViewToolbar {"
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
                   "}")
            .arg(colors.toolbarBackground,
                 colors.border,
                 colors.toolbarButtonBackground,
                 colors.menuHover);
    }

    const char* kResourcePrefix = ":/RobotView/resources/";
    const QSize kIconSize(22, 22);
}

RobotOsgViewToolbar::RobotOsgViewToolbar(QWidget* parent)
    : QWidget(parent)
{
    setObjectName(QStringLiteral("RobotOsgViewToolbar"));
    setAttribute(Qt::WA_StyledBackground, true);
    applyTheme();

    auto* layout = new QHBoxLayout(this);
    layout->setContentsMargins(6, 4, 6, 4);
    layout->setSpacing(4);

    auto addButton = [this, layout](const char* iconFile, const QString& tooltip,
                                    void (RobotOsgViewToolbar::*signal)()) {
        auto* button = new QToolButton;
        button->setIcon(QIcon(QString::fromUtf8(kResourcePrefix) + QString::fromUtf8(iconFile)));
        button->setIconSize(kIconSize);
        button->setToolTip(tooltip);
        button->setToolButtonStyle(Qt::ToolButtonIconOnly);
        button->setAutoRaise(false);
        button->setCursor(Qt::PointingHandCursor);
        connect(button, &QToolButton::clicked, this, signal);
        layout->addWidget(button);
    };

    auto* undoRedoSeparator = new QWidget;
    undoRedoSeparator->setFixedWidth(8);
    layout->addWidget(undoRedoSeparator);

    undoButton_ = new QToolButton;
    undoButton_->setIcon(QIcon(QString::fromUtf8(kResourcePrefix) + QStringLiteral("osg_undo.svg")));
    undoButton_->setIconSize(kIconSize);
    undoButton_->setToolTip(tr("撤销"));
    undoButton_->setToolButtonStyle(Qt::ToolButtonIconOnly);
    undoButton_->setAutoRaise(false);
    undoButton_->setEnabled(false);
    undoButton_->setCursor(Qt::PointingHandCursor);
    connect(undoButton_, &QToolButton::clicked, this, &RobotOsgViewToolbar::undoRequested);
    layout->addWidget(undoButton_);

    redoButton_ = new QToolButton;
    redoButton_->setIcon(QIcon(QString::fromUtf8(kResourcePrefix) + QStringLiteral("osg_redo.svg")));
    redoButton_->setIconSize(kIconSize);
    redoButton_->setToolTip(tr("重做"));
    redoButton_->setToolButtonStyle(Qt::ToolButtonIconOnly);
    redoButton_->setAutoRaise(false);
    redoButton_->setEnabled(false);
    redoButton_->setCursor(Qt::PointingHandCursor);
    connect(redoButton_, &QToolButton::clicked, this, &RobotOsgViewToolbar::redoRequested);
    layout->addWidget(redoButton_);

    auto* viewSeparator = new QWidget;
    viewSeparator->setFixedWidth(8);
    layout->addWidget(viewSeparator);

    addButton("osg_view_front.svg", tr("前视"), &RobotOsgViewToolbar::viewFrontRequested);
    addButton("osg_view_back.svg", tr("后视"), &RobotOsgViewToolbar::viewBackRequested);
    addButton("osg_view_left.svg", tr("左视"), &RobotOsgViewToolbar::viewLeftRequested);
    addButton("osg_view_right.svg", tr("右视"), &RobotOsgViewToolbar::viewRightRequested);
    addButton("osg_view_top.svg", tr("顶视"), &RobotOsgViewToolbar::viewTopRequested);
    addButton("osg_view_bottom.svg", tr("底视"), &RobotOsgViewToolbar::viewBottomRequested);
    addButton("osg_view_iso1.svg", tr("轴测1"), &RobotOsgViewToolbar::viewIsoFrontRightRequested);
    addButton("osg_view_iso2.svg", tr("轴测2"), &RobotOsgViewToolbar::viewIsoBackLeftRequested);

    auto* separator = new QWidget;
    separator->setFixedWidth(8);
    layout->addWidget(separator);

    addButton("osg_zoom_in.svg", tr("放大"), &RobotOsgViewToolbar::zoomInRequested);
    addButton("osg_zoom_out.svg", tr("缩小"), &RobotOsgViewToolbar::zoomOutRequested);
    addButton("osg_frame_all.svg", tr("全览"), &RobotOsgViewToolbar::frameContentRequested);

    auto* renderSeparator = new QWidget;
    renderSeparator->setFixedWidth(8);
    layout->addWidget(renderSeparator);

    addButton("osg_render.svg", tr("渲染"), &RobotOsgViewToolbar::renderRequested);

    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
}

void RobotOsgViewToolbar::applyTheme()
{
    setStyleSheet(toolbarStyleSheet(RobotAppTheme::colorsFor(RobotAppTheme::currentTheme())));
}

void RobotOsgViewToolbar::setUndoEnabled(bool enabled)
{
    if (undoButton_)
    {
        undoButton_->setEnabled(enabled);
    }
}

void RobotOsgViewToolbar::setRedoEnabled(bool enabled)
{
    if (redoButton_)
    {
        redoButton_->setEnabled(enabled);
    }
}

void RobotOsgViewToolbar::setUndoToolTip(const QString& text)
{
    if (undoButton_)
    {
        undoButton_->setToolTip(text);
    }
}

void RobotOsgViewToolbar::setRedoToolTip(const QString& text)
{
    if (redoButton_)
    {
        redoButton_->setToolTip(text);
    }
}
