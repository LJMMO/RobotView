#include "ui/RobotAppTheme.h"

#include <QApplication>
#include <QPalette>
#include <QSettings>

namespace
{
    constexpr const char* kSettingsOrg = "Robot";
    constexpr const char* kSettingsApp = "RobotView";
    constexpr const char* kThemeKey = "ui/theme";

    RobotAppTheme::ThemeId gCurrentTheme = RobotAppTheme::ThemeId::Gray;

    QString buildStyleSheet(const RobotAppTheme::ThemeColors& colors)
    {
        return QString::fromUtf8(R"(
QWidget {
    background-color: %1;
    color: %8;
    font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
    font-size: 13px;
}
QMainWindow {
    background-color: %1;
}
QMenuBar {
    background-color: %1;
    color: %8;
    border-bottom: 1px solid %2;
    padding: 2px 0;
}
QMenuBar::item {
    background: transparent;
    padding: 4px 10px;
}
QMenuBar::item:selected {
    background: %3;
    border-radius: 4px;
}
QMenu {
    background-color: %1;
    color: %8;
    border: 1px solid %2;
}
QMenu::item:selected {
    background-color: %3;
}
QDockWidget {
    background: %1;
    titlebar-close-icon: url(none);
    titlebar-normal-icon: url(none);
    color: %8;
}
QDockWidget::title {
    background: %4;
    border-bottom: 1px solid %2;
    padding: 6px 8px;
    font-weight: 600;
}
QStatusBar {
    background: %4;
    color: %9;
    border-top: 1px solid %2;
}
QPushButton {
    min-height: 28px;
    padding: 4px 12px;
    border: 1px solid %2;
    border-radius: 4px;
    background: %5;
    color: %8;
}
QPushButton:hover {
    background: %3;
    border-color: %11;
}
QPushButton:pressed {
    background: %10;
}
QToolButton {
    background: %5;
    color: %8;
    border: 1px solid %2;
    border-radius: 4px;
    padding: 2px;
}
QToolButton:hover {
    background: %3;
    border-color: %11;
}
QToolButton:pressed {
    background: %10;
}
QPushButton#primaryButton {
    background: %12;
    color: #ffffff;
    border-color: %12;
    font-weight: bold;
}
QPushButton#primaryButton:hover {
    background: %13;
}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox, QPlainTextEdit, QTextEdit {
    background: %6;
    color: %8;
    border: 1px solid %2;
    border-radius: 4px;
    padding: 2px 6px;
    selection-background-color: %14;
}
QTableWidget {
    background: %6;
    alternate-background-color: %4;
    gridline-color: %2;
    selection-background-color: %14;
    selection-color: %8;
    border: 1px solid %2;
}
QHeaderView::section {
    background: %4;
    color: %9;
    border: none;
    border-right: 1px solid %2;
    border-bottom: 1px solid %2;
    padding: 4px 8px;
}
QScrollArea {
    background: %1;
    border: none;
}
QScrollArea > QWidget#qt_scrollarea_viewport,
QAbstractScrollArea > QWidget#qt_scrollarea_viewport {
    background: %6;
    color: %8;
}
QTreeView, QListView, QTreeWidget, QListWidget, QTableView {
    background: %6;
    color: %8;
    alternate-background-color: %4;
    border: 1px solid %2;
    selection-background-color: %14;
    selection-color: %8;
}
QTreeView::item:selected, QListView::item:selected,
QTreeWidget::item:selected, QListWidget::item:selected {
    background: %14;
    color: %8;
}
QTabWidget::pane {
    background: %1;
    border: 1px solid %2;
}
QTabBar::tab {
    background: %5;
    color: %8;
    border: 1px solid %2;
    padding: 4px 10px;
}
QTabBar::tab:selected {
    background: %6;
}
QScrollBar:vertical {
    background: %7;
    width: 10px;
    margin: 0;
}
QScrollBar::handle:vertical {
    background: %2;
    border-radius: 4px;
    min-height: 24px;
}
QScrollBar::handle:vertical:hover {
    background: %9;
}
QGroupBox {
    font-weight: bold;
    border: 1px solid %2;
    border-radius: 6px;
    margin-top: 10px;
    padding-top: 8px;
    background: %6;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
    color: %8;
}
QLabel {
    background: transparent;
    color: %8;
}
QToolTip {
    background-color: %6;
    color: %8;
    border: 1px solid %2;
    padding: 4px 8px;
}
)")
            .arg(colors.surface,
                 colors.border,
                 colors.menuHover,
                 colors.panel,
                 colors.buttonBackground,
                 colors.inputBackground,
                 colors.scrollBackground,
                 colors.primaryText,
                 colors.mutedText,
                 colors.buttonPressedBackground,
                 colors.buttonHoverBorder,
                 colors.accent,
                 colors.accentHover,
                 colors.selectionBackground);
    }

    RobotAppTheme::ThemeColors grayColors()
    {
        RobotAppTheme::ThemeColors colors;
        colors.window = QColor(245, 245, 245);
        colors.windowText = QColor(32, 33, 36);
        colors.base = QColor(250, 250, 250);
        colors.alternateBase = QColor(238, 238, 238);
        colors.text = QColor(32, 33, 36);
        colors.button = QColor(238, 238, 238);
        colors.buttonText = QColor(32, 33, 36);
        colors.highlight = QColor(210, 227, 252);
        colors.highlightedText = QColor(32, 33, 36);
        colors.viewerBackground = QColor(240, 240, 240);

        colors.surface = QStringLiteral("#f5f5f5");
        colors.panel = QStringLiteral("#eeeeee");
        colors.elevated = QStringLiteral("#e8e8e8");
        colors.inputBackground = QStringLiteral("#fafafa");
        colors.buttonBackground = QStringLiteral("#eeeeee");
        colors.scrollBackground = QStringLiteral("#eeeeee");
        colors.border = QStringLiteral("#d0d0d0");
        colors.menuHover = QStringLiteral("#e8f0fe");
        colors.toolbarBackground = QStringLiteral("rgba(245, 245, 245, 230)");
        colors.toolbarButtonBackground = QStringLiteral("#eeeeee");
        colors.mutedText = QStringLiteral("#80868b");
        colors.primaryText = QStringLiteral("#202124");
        colors.selectionBackground = QStringLiteral("#d2e3fc");
        colors.buttonPressedBackground = QStringLiteral("#d2e3fc");
        colors.buttonHoverBorder = QStringLiteral("#7baaf7");
        colors.accent = QStringLiteral("#1a73e8");
        colors.accentHover = QStringLiteral("#1765cc");
        return colors;
    }

    RobotAppTheme::ThemeColors blackColors()
    {
        RobotAppTheme::ThemeColors colors;
        colors.window = QColor(18, 18, 18);
        colors.windowText = QColor(232, 234, 237);
        colors.base = QColor(30, 30, 30);
        colors.alternateBase = QColor(42, 42, 42);
        colors.text = QColor(232, 234, 237);
        colors.button = QColor(48, 48, 48);
        colors.buttonText = QColor(232, 234, 237);
        colors.highlight = QColor(138, 180, 248);
        colors.highlightedText = QColor(18, 18, 18);
        colors.viewerBackground = QColor(24, 24, 24);

        colors.surface = QStringLiteral("#121212");
        colors.panel = QStringLiteral("#1e1e1e");
        colors.elevated = QStringLiteral("#2a2a2a");
        colors.inputBackground = QStringLiteral("#2a2a2a");
        colors.buttonBackground = QStringLiteral("#303030");
        colors.scrollBackground = QStringLiteral("#1e1e1e");
        colors.border = QStringLiteral("#3c3c3c");
        colors.menuHover = QStringLiteral("#3c4043");
        colors.toolbarBackground = QStringLiteral("rgba(18, 18, 18, 230)");
        colors.toolbarButtonBackground = QStringLiteral("#303030");
        colors.mutedText = QStringLiteral("#9aa0a6");
        colors.primaryText = QStringLiteral("#e8eaed");
        colors.selectionBackground = QStringLiteral("#394457");
        colors.buttonPressedBackground = QStringLiteral("#404040");
        colors.buttonHoverBorder = QStringLiteral("#8ab4f8");
        colors.accent = QStringLiteral("#8ab4f8");
        colors.accentHover = QStringLiteral("#669df6");
        return colors;
    }

    RobotAppTheme::ThemeColors lightColors()
    {
        RobotAppTheme::ThemeColors colors;
        colors.window = QColor(255, 255, 255);
        colors.windowText = QColor(32, 33, 36);
        colors.base = QColor(255, 255, 255);
        colors.alternateBase = QColor(248, 249, 250);
        colors.text = QColor(32, 33, 36);
        colors.button = QColor(255, 255, 255);
        colors.buttonText = QColor(32, 33, 36);
        colors.highlight = QColor(210, 227, 252);
        colors.highlightedText = QColor(32, 33, 36);
        colors.viewerBackground = QColor(255, 255, 255);

        colors.surface = QStringLiteral("#ffffff");
        colors.panel = QStringLiteral("#f8f9fa");
        colors.elevated = QStringLiteral("#f1f3f4");
        colors.inputBackground = QStringLiteral("#ffffff");
        colors.buttonBackground = QStringLiteral("#ffffff");
        colors.scrollBackground = QStringLiteral("#f8f9fa");
        colors.border = QStringLiteral("#dadce0");
        colors.menuHover = QStringLiteral("#e8f0fe");
        colors.toolbarBackground = QStringLiteral("rgba(255, 255, 255, 230)");
        colors.toolbarButtonBackground = QStringLiteral("#ffffff");
        colors.mutedText = QStringLiteral("#80868b");
        colors.primaryText = QStringLiteral("#202124");
        colors.selectionBackground = QStringLiteral("#d2e3fc");
        colors.buttonPressedBackground = QStringLiteral("#d2e3fc");
        colors.buttonHoverBorder = QStringLiteral("#7baaf7");
        colors.accent = QStringLiteral("#1a73e8");
        colors.accentHover = QStringLiteral("#1765cc");
        return colors;
    }
}

RobotAppTheme::ThemeId RobotAppTheme::currentTheme()
{
    return gCurrentTheme;
}

RobotAppTheme::ThemeId RobotAppTheme::loadSavedTheme()
{
    QSettings settings(kSettingsOrg, kSettingsApp);
    const int value = settings.value(kThemeKey, static_cast<int>(ThemeId::Gray)).toInt();
    if (value == static_cast<int>(ThemeId::Light))
    {
        return ThemeId::Light;
    }
    if (value == static_cast<int>(ThemeId::Black))
    {
        return ThemeId::Black;
    }
    return ThemeId::Gray;
}

void RobotAppTheme::saveTheme(ThemeId theme)
{
    QSettings settings(kSettingsOrg, kSettingsApp);
    settings.setValue(kThemeKey, static_cast<int>(theme));
}

RobotAppTheme::ThemeColors RobotAppTheme::colorsFor(ThemeId theme)
{
    switch (theme)
    {
    case ThemeId::Light:
        return lightColors();
    case ThemeId::Black:
        return blackColors();
    case ThemeId::Gray:
    default:
        return grayColors();
    }
}

QString RobotAppTheme::styleSheetFor(ThemeId theme)
{
    return buildStyleSheet(colorsFor(theme));
}

void RobotAppTheme::applyTheme(QApplication* app, ThemeId theme)
{
    if (!app)
    {
        return;
    }

    gCurrentTheme = theme;
    const ThemeColors colors = colorsFor(theme);

    QPalette palette;
    palette.setColor(QPalette::Window, colors.window);
    palette.setColor(QPalette::WindowText, colors.windowText);
    palette.setColor(QPalette::Base, colors.base);
    palette.setColor(QPalette::AlternateBase, colors.alternateBase);
    palette.setColor(QPalette::Text, colors.text);
    palette.setColor(QPalette::Button, colors.button);
    palette.setColor(QPalette::ButtonText, colors.buttonText);
    palette.setColor(QPalette::Highlight, colors.highlight);
    palette.setColor(QPalette::HighlightedText, colors.highlightedText);
    app->setPalette(palette);
    app->setStyleSheet(styleSheetFor(theme));
}

void RobotAppTheme::setTheme(QApplication* app, ThemeId theme)
{
    saveTheme(theme);
    applyTheme(app, theme);
}

void RobotAppTheme::applyLightTheme(QApplication* app)
{
    applyTheme(app, ThemeId::Light);
}
