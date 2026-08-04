#include "app/RobotJunDocument.h"

#include "io/RobotJunProject.h"
#include "ui/RobotWorkspaceModule.h"

void RobotJunDocument::setModules(const QList<RobotWorkspaceModule*>& modules)
{
    modules_ = modules;
}

bool RobotJunDocument::saveAs(const QString& filePath, QString& errorMessage)
{
    errorMessage.clear();
    if (filePath.isEmpty())
    {
        errorMessage = QStringLiteral("工程路径为空。");
        return false;
    }

    RobotJunProjectWriter writer(filePath);
    if (!writer.isOpen())
    {
        errorMessage = writer.errorString();
        return false;
    }

    for (RobotWorkspaceModule* module : modules_)
    {
        if (module == nullptr)
        {
            continue;
        }
        QString moduleError;
        if (!module->saveToProject(writer, moduleError))
        {
            errorMessage = moduleError.isEmpty()
                ? QStringLiteral("模块 %1 保存失败。").arg(module->title())
                : moduleError;
            return false;
        }
    }

    if (!writer.finish())
    {
        errorMessage = writer.errorString();
        return false;
    }

    currentPath_ = filePath;
    return true;
}

bool RobotJunDocument::open(const QString& filePath, QString& errorMessage)
{
    errorMessage.clear();

    RobotJunProjectReader reader(filePath);
    if (!reader.isValid())
    {
        errorMessage = reader.errorString();
        return false;
    }

    // 先整体清空，避免旧工程对象与新工程混在一起。
    reset();

    for (RobotWorkspaceModule* module : modules_)
    {
        if (module == nullptr)
        {
            continue;
        }
        QString moduleError;
        if (!module->loadFromProject(reader, moduleError))
        {
            errorMessage = moduleError.isEmpty()
                ? QStringLiteral("模块 %1 加载失败。").arg(module->title())
                : moduleError;
            return false;
        }
    }

    currentPath_ = filePath;
    return true;
}

void RobotJunDocument::reset()
{
    // 逆序清理：设备先于场景退出，机械臂节点才不会残留在视口里。
    for (int index = modules_.size() - 1; index >= 0; --index)
    {
        if (RobotWorkspaceModule* module = modules_.at(index))
        {
            module->resetProjectData();
        }
    }
    currentPath_.clear();
}
