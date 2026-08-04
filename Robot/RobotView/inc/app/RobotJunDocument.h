#ifndef _ROBOTVIEW_JUN_DOCUMENT_H_
#define _ROBOTVIEW_JUN_DOCUMENT_H_

#include <QList>
#include <QString>

class RobotWorkspaceModule;

// .jun 工程文档：按固定顺序驱动各工作区模块读写工程包。
// 保存与加载都遵循 场景 → 设备 → 程序 → 标定 的顺序，
// 因为运动程序通过 sceneObjectId 引用场景点位。
class RobotJunDocument
{
public:
    RobotJunDocument() = default;

    // modules 的顺序即读写顺序，由外壳按依赖关系给定。
    void setModules(const QList<RobotWorkspaceModule*>& modules);

    bool saveAs(const QString& filePath, QString& errorMessage);
    bool open(const QString& filePath, QString& errorMessage);
    void reset();

    const QString& currentPath() const { return currentPath_; }
    bool hasPath() const { return !currentPath_.isEmpty(); }

private:
    QList<RobotWorkspaceModule*> modules_;
    QString currentPath_;
};

#endif // _ROBOTVIEW_JUN_DOCUMENT_H_
