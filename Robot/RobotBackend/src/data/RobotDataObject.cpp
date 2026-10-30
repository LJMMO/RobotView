#include "data/RobotDataObject.h"

#include <QFileInfo>

namespace
{
    bool isInternalMetadataKey(const QString& key)
    {
        return key == RobotDataMetadataKey::order() ||
               key == RobotDataMetadataKey::allowsClearChildren() ||
               key == RobotDataMetadataKey::dockVisible() ||
               key == RobotDataMetadataKey::dockPinned() ||
               key == RobotDataMetadataKey::dockWidgetObjectName() ||
               key == QStringLiteral("instructions") ||
               key == QStringLiteral("programSet");
    }
}

QString robotDataSideLabel(RobotDataSide side)
{
    switch (side)
    {
    case RobotDataSide::Frontend:
        return QStringLiteral("前端");
    case RobotDataSide::Backend:
        return QStringLiteral("后端");
    }

    return QStringLiteral("未知");
}

QString robotDataKindLabel(RobotDataKind kind)
{
    switch (kind)
    {
    case RobotDataKind::Root:
        return QStringLiteral("根节点");
    case RobotDataKind::Branch:
        return QStringLiteral("分支");
    case RobotDataKind::Page:
        return QStringLiteral("页面");
    case RobotDataKind::Dock:
        return QStringLiteral("停靠面板");
    case RobotDataKind::View:
        return QStringLiteral("视图");
    case RobotDataKind::Panel:
        return QStringLiteral("面板");
    case RobotDataKind::Manager:
        return QStringLiteral("管理器");
    case RobotDataKind::Settings:
        return QStringLiteral("设置");
    case RobotDataKind::Session:
        return QStringLiteral("会话");
    case RobotDataKind::Collection:
        return QStringLiteral("集合");
    case RobotDataKind::Sample:
        return QStringLiteral("样本");
    case RobotDataKind::SceneObject:
        return QStringLiteral("场景对象");
    case RobotDataKind::PointCloud:
        return QStringLiteral("点云");
    case RobotDataKind::CadModel:
        return QStringLiteral("模型");
    case RobotDataKind::Device:
        return QStringLiteral("设备");
    case RobotDataKind::RobotArm:
        return QStringLiteral("机械臂");
    case RobotDataKind::RobotProgram:
        return QStringLiteral("程序");
    case RobotDataKind::TrajectoryPoint:
        return QStringLiteral("轨迹点");
    case RobotDataKind::RuntimeObject:
        return QStringLiteral("运行对象");
    }

    return QStringLiteral("未知对象");
}

QString robotDataObjectDisplaySummary(const RobotDataObject& object)
{
    QStringList segments;

    if (!object.sourcePath.isEmpty())
    {
        const QFileInfo fileInfo(object.sourcePath);
        segments << QStringLiteral("源: %1").arg(fileInfo.fileName());
    }

    for (auto it = object.metadata.constBegin(); it != object.metadata.constEnd(); ++it)
    {
        if (isInternalMetadataKey(it.key()))
        {
            continue;
        }

        const QString value = it.value().toString();
        if (value.isEmpty())
        {
            continue;
        }

        segments << QStringLiteral("%1: %2").arg(it.key(), value);
    }

    return segments.join(QStringLiteral(" · "));
}
