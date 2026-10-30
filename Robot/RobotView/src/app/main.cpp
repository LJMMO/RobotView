#include "app/RobotView.h"
#include "app/RobotAppSettings.h"
#include "app/RobotPayloadCodecRegistration.h"
#include "ui/RobotAppTheme.h"
#include "ui/RobotInputEditHelper.h"

#include <QtWidgets/QApplication>

int main(int argc, char *argv[])
{
    QApplication::setAttribute(Qt::AA_ShareOpenGLContexts);
    QApplication app(argc, argv);
    // 必须早于任何文档创建：跨进程消息桥接需在此注册全部载荷类型的 JSON 编解码器。
    robotRegisterPayloadCodecs();
    RobotAppSettings::instance().load();
    RobotAppTheme::applyTheme(&app, RobotAppTheme::loadSavedTheme());
    RobotInputEditHelper::installGlobal(&app);
    RobotView window;
    RobotInputEditHelper::installForWidgetTree(&window);
    window.setWindowState(window.windowState() | Qt::WindowMaximized);
    window.show();
    return app.exec();
}
