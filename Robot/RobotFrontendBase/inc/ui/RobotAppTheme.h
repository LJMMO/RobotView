#ifndef _ROBOTVIEW_APP_THEME_H_
#define _ROBOTVIEW_APP_THEME_H_
#include "RobotExport.h"

#include <QColor>
#include <QString>

class QApplication;

namespace RobotAppTheme
{
enum class ThemeId
{
    Gray = 0,
    Light = 1,
    Black = 2
};

struct ThemeColors
{
    QColor window;
    QColor windowText;
    QColor base;
    QColor alternateBase;
    QColor text;
    QColor button;
    QColor buttonText;
    QColor highlight;
    QColor highlightedText;
    QColor viewerBackground;

    QString surface;
    QString panel;
    QString elevated;
    QString inputBackground;
    QString buttonBackground;
    QString scrollBackground;
    QString border;
    QString menuHover;
    QString toolbarBackground;
    QString toolbarButtonBackground;
    QString mutedText;
    QString primaryText;
    QString selectionBackground;
    QString buttonPressedBackground;
    QString buttonHoverBorder;
    QString accent;
    QString accentHover;
};

ROBOTFRONTENDBASE_API ThemeId currentTheme();
ROBOTFRONTENDBASE_API ThemeId loadSavedTheme();
void ROBOTFRONTENDBASE_API saveTheme(ThemeId theme);
ROBOTFRONTENDBASE_API ThemeColors colorsFor(ThemeId theme);
QString ROBOTFRONTENDBASE_API styleSheetFor(ThemeId theme);
void ROBOTFRONTENDBASE_API applyTheme(QApplication* app, ThemeId theme);
void ROBOTFRONTENDBASE_API setTheme(QApplication* app, ThemeId theme);

// Kept for compatibility; applies the white/light theme.
void ROBOTFRONTENDBASE_API applyLightTheme(QApplication* app);
}

#endif // _ROBOTVIEW_APP_THEME_H_
