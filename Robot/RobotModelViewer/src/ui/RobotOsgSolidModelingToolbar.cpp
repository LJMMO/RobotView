#include "ui/RobotOsgSolidModelingToolbar.h"
#include "ui/RobotAppTheme.h"

#include <QHBoxLayout>
#include <QComboBox>
#include <QToolButton>

namespace
{
    QString toolbarStyleSheet(const RobotAppTheme::ThemeColors& colors)
    {
        return QStringLiteral(
                   "QWidget#RobotOsgSolidModelingToolbar {"
                   "  background-color: %1;"
                   "  border: 1px solid %2;"
                   "  border-radius: 8px;"
                   "}"
                   "QToolButton {"
                   "  background-color: %3;"
                   "  border: 1px solid %2;"
                   "  border-radius: 4px;"
                   "  padding: 4px 8px;"
                   "  min-height: 28px;"
                   "}"
                   "QToolButton:hover {"
                   "  background-color: %4;"
                   "  border-color: #7baaf7;"
                   "}"
                   "QToolButton:pressed {"
                   "  background-color: #d2e3fc;"
                   "}"
                   "QToolButton:checked {"
                   "  background-color: #d2e3fc;"
                   "  border-color: #1a73e8;"
                   "}")
            .arg(colors.toolbarBackground,
                 colors.border,
                 colors.toolbarButtonBackground,
                 colors.menuHover);
    }

    constexpr int kDrawToolButtonStart = 1;
    constexpr int kDrawToolButtonCount = 4;
}

RobotOsgSolidModelingToolbar::RobotOsgSolidModelingToolbar(QWidget* parent)
    : QWidget(parent)
{
    setObjectName(QStringLiteral("RobotOsgSolidModelingToolbar"));
    setAttribute(Qt::WA_StyledBackground, true);
    applyTheme();

    auto* layout = new QHBoxLayout(this);
    layout->setContentsMargins(6, 4, 6, 4);
    layout->setSpacing(4);

    auto addSeparator = [layout]() {
        auto* separator = new QWidget;
        separator->setFixedWidth(8);
        layout->addWidget(separator);
    };

    addTextButton(layout, tr("顶点草图"), tr("选择模型上 3 个顶点定义草图平面"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::vertexSketchRequested);

    addSeparator();

    addTextButton(layout, tr("直线"), tr("在视口草图平面上绘制直线（端点可吸附）"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::lineToolRequested);

    addTextButton(layout, tr("圆弧"), tr("依次点击起点、终点、弧上点绘制圆弧"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::arcToolRequested);

    addTextButton(layout, tr("矩形"), tr("在视口草图平面上绘制矩形"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::rectangleToolRequested);

    addTextButton(layout, tr("圆"), tr("在视口草图平面上绘制圆"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::circleToolRequested);

    addSeparator();

    extrudeDirectionCombo_ = new QComboBox(this);
    extrudeDirectionCombo_->addItem(tr("单向拉伸"));
    extrudeDirectionCombo_->addItem(tr("反向拉伸"));
    extrudeDirectionCombo_->addItem(tr("中平面"));
    extrudeDirectionCombo_->setToolTip(tr("拉伸方向"));
    extrudeDirectionCombo_->setMinimumWidth(88);
    layout->addWidget(extrudeDirectionCombo_);

    addTextButton(layout, tr("拉伸"), tr("对当前草图拉伸凸台"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::extrudeBossRequested);

    addTextButton(layout, tr("切除"), tr("对当前草图拉伸切除"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::extrudeCutRequested);

    addTextButton(layout, tr("应用"), tr("应用草图并重建"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::applySketchRequested);

    addSeparator();

    addTextButton(layout, tr("退出"), tr("退出 Solid 建模模式"));
    connect(sketchToolButtons_.last(), &QToolButton::clicked, this, &RobotOsgSolidModelingToolbar::exitModelingRequested);

    setActiveTool(0);
    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
}

QToolButton* RobotOsgSolidModelingToolbar::addTextButton(
    QHBoxLayout* layout,
    const QString& text,
    const QString& tooltip)
{
    auto* button = new QToolButton;
    button->setText(text);
    button->setToolTip(tooltip);
    button->setToolButtonStyle(Qt::ToolButtonTextOnly);
    button->setAutoRaise(false);
    button->setCheckable(true);
    button->setCursor(Qt::PointingHandCursor);
    layout->addWidget(button);
    sketchToolButtons_.append(button);
    return button;
}

void RobotOsgSolidModelingToolbar::setActiveTool(int toolIndex)
{
    activeToolIndex_ = toolIndex;
    for (int index = 0; index < sketchToolButtons_.size(); ++index)
    {
        const bool isDrawTool =
            index >= kDrawToolButtonStart &&
            index < kDrawToolButtonStart + kDrawToolButtonCount;
        if (isDrawTool)
        {
            sketchToolButtons_[index]->setChecked(index - kDrawToolButtonStart == toolIndex);
        }
        else
        {
            sketchToolButtons_[index]->setChecked(false);
        }
    }
}

void RobotOsgSolidModelingToolbar::applyTheme()
{
    setStyleSheet(toolbarStyleSheet(RobotAppTheme::colorsFor(RobotAppTheme::currentTheme())));
}

int RobotOsgSolidModelingToolbar::extrudeDirectionIndex() const
{
    return extrudeDirectionCombo_ ? extrudeDirectionCombo_->currentIndex() : 0;
}
