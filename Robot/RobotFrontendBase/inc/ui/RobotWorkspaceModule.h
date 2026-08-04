#ifndef _ROBOTFRONTENDBASE_WORKSPACE_MODULE_H_
#define _ROBOTFRONTENDBASE_WORKSPACE_MODULE_H_
#include "RobotExport.h"

#include <QString>
#include <QList>

#include <Qt>
#include <functional>

class QWidget;
class ROBOTFRONTENDBASE_API RobotDataManager;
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
    struct DockSpec
    {
        QString title;
        QWidget* widget = nullptr;
        Qt::DockWidgetArea area = Qt::LeftDockWidgetArea;
        // preferredWidth：左侧停靠面板最小宽度（像素）；初始布局也会参考该值，用户可拖大。
        int preferredWidth = 320;
        // 同一停靠区域内，相同 tabGroup 的面板会被合并为标签页。空表示不合并。
        QString tabGroup;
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

    // 页面被激活 / 离开时回调。
    virtual void activate();
    virtual void deactivate();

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

private:
    DirtyNotifier dirtyNotifier_;
};

#endif // _ROBOTFRONTENDBASE_WORKSPACE_MODULE_H_
