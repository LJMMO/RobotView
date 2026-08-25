#include "app/RobotView.h"
#include "app/RobotAppSettings.h"
#include "ui/RobotAppTheme.h"
#include "ui/RobotInputEditHelper.h"

#include <QtWidgets/QApplication>

int main(int argc, char *argv[])
{
    QApplication::setAttribute(Qt::AA_ShareOpenGLContexts);
    QApplication app(argc, argv);
    RobotAppSettings::instance().load();
    RobotAppTheme::applyTheme(&app, RobotAppTheme::loadSavedTheme());
    RobotInputEditHelper::installGlobal(&app);
    RobotView window;
    RobotInputEditHelper::installForWidgetTree(&window);
    window.setWindowState(window.windowState() | Qt::WindowMaximized);
    window.show();
    return app.exec();
}
