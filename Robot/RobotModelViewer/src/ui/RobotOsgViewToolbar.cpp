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

    auto* operationSeparator = new QWidget;
    operationSeparator->setFixedWidth(4);
    layout->addWidget(operationSeparator);

    addButton("osg_model_operation.svg", tr("模型操作"), &RobotOsgViewToolbar::modelOperationRequested);

    auto* modelingSeparator = new QWidget;
    modelingSeparator->setFixedWidth(4);
    layout->addWidget(modelingSeparator);

    addButton("osg_solid_modeling.svg", tr("Solid 建模"), &RobotOsgViewToolbar::solidModelingRequested);

    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
}

void RobotOsgViewToolbar::applyTheme()
{
    setStyleSheet(toolbarStyleSheet(RobotAppTheme::colorsFor(RobotAppTheme::currentTheme())));
}
