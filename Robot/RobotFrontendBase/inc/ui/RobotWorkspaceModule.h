#ifndef _ROBOTFRONTENDBASE_WORKSPACE_MODULE_H_
#define _ROBOTFRONTENDBASE_WORKSPACE_MODULE_H_
#include "RobotExport.h"

#include <QString>
#include <QList>

#include <Qt>
#include <functional>

class QWidget;
class ROBOTFRONTENDBASE_API RobotDataManager;
class RobotMessageBus;
class RobotPropertyPayload;
class RobotJunProjectWriter;
class RobotJunProjectReader;

// 前端「工作区模块」接口（纯抽象接口，非 QObject）。
// 每个功能库（手眼标定、三维预览等）用一个 QWidget 派生类实现该接口，向外壳提供：
//   - 中心页面
//   - 需要的停靠面板
//   - 数据管理器接入点
// 外壳(RobotView)只通过该接口操作功能模块，不直接依赖功能库内部控件。
class ROBOTFRONTENDBASE_API RobotWorkspaceModule
{
public:
    enum class DockRole
    {
        Normal = 0,
        ArmProperties = 1,
    };

    struct DockSpec
    {
        QString dockId;
        QString title;
        QWidget* widget = nullptr;
        Qt::DockWidgetArea area = Qt::LeftDockWidgetArea;
        int preferredWidth = 320;
        QString tabGroup;
        DockRole role = DockRole::Normal;
    };

    RobotWorkspaceModule();
    virtual ~RobotWorkspaceModule();

    // 唯一标识与菜单显示名。
    virtual QString moduleId() const = 0;
    virtual QString title() const = 0;

    // 该功能在中心区域的主页面（外壳负责放入页面栈）。
    virtual QWidget* centralWidget() = 0;

    // 该功能需要的停靠面板。
    virtual QList<DockSpec> docks() const = 0;

    // 注入全局数据管理器，模块据此注册自己的对象。
    virtual void setDataManager(RobotDataManager* manager);

    // 注入全局消息总线。模块据此发布与订阅跨模块消息，不再经由外壳两两接线。
    virtual void setMessageBus(RobotMessageBus* bus);
    RobotMessageBus* messageBus() const { return messageBus_; }

    // 页面被激活 / 离开时回调。
    virtual void activate();
    virtual void deactivate();

    virtual void onDockActivated(const QString& dockId, bool active);
    virtual void onDockDeactivated(const QString& dockId);

    virtual void initializeModule();
    virtual void saveModuleSettings();

    // 主题与应用设置变化时回调。
    virtual void applyThemeToModule();
    virtual void applyAppSettingsToModule();

    // .jun 工程包读写。模块把自己负责的数据写入 / 读出对应的条目。
    // 默认空实现，不参与工程保存的模块无需重写。
    virtual bool saveToProject(RobotJunProjectWriter& writer, QString& errorMessage);
    virtual bool loadFromProject(RobotJunProjectReader& reader, QString& errorMessage);

    // 新建工程 / 加载前清空模块自身状态。
    virtual void resetProjectData();

    using DirtyNotifier = std::function<void()>;
    virtual void setDirtyNotifier(DirtyNotifier notifier);

protected:
    void notifyDirty() const;

    /// 便捷发布：自动填入本模块的 moduleId 作为消息来源。总线未注入时静默丢弃。
    void publishMessage(const QString& topic, const RobotPropertyPayload& payload) const;

private:
    DirtyNotifier dirtyNotifier_;
    RobotMessageBus* messageBus_ = nullptr;
};

#endif // _ROBOTFRONTENDBASE_WORKSPACE_MODULE_H_
