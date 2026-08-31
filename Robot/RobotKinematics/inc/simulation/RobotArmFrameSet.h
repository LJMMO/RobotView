#ifndef _ROBOTKINEMATICS_ARM_FRAME_SET_H_
#define _ROBOTKINEMATICS_ARM_FRAME_SET_H_
#include "RobotExport.h"

#include "core/RobotTypes.h"

#include <QString>
#include <QMetaType>
#include <QVector>

enum class ROBOTKINEMATICS_API RobotArmFrameKind
{
    User = 0,
    Tool = 1,
};

QString ROBOTKINEMATICS_API robotArmFrameKindLabel(RobotArmFrameKind kind);

struct ROBOTKINEMATICS_API RobotArmFrameEntry
{
    QString id;
    QString name;
    RobotArmFrameKind kind = RobotArmFrameKind::User;
    int controllerIndex = 0;
    /// 用户坐标系：相对基座/世界的位姿。
    Pose6d poseInWorld{};
    /// 工具坐标系：相对法兰（末端）的偏置位姿。
    Pose6d poseInFlange{};
    QString sceneObjectId;
    /// 是否在三维视口显示该坐标系轴。
    bool visibleInViewport = true;
};

/// 单台机械臂下的用户坐标系 / 工具坐标系注册表。
class ROBOTKINEMATICS_API RobotArmFrameSet
{
public:
    static QString defaultUserFrameId();
    static QString defaultToolFrameId();

    static RobotArmFrameSet createDefault();

    const QVector<RobotArmFrameEntry>& entries() const { return entries_; }
    QVector<RobotArmFrameEntry>& entries() { return entries_; }

    QString activeUserFrameId() const { return activeUserFrameId_; }
    QString activeToolFrameId() const { return activeToolFrameId_; }
    void setActiveUserFrameId(const QString& frameId);
    void setActiveToolFrameId(const QString& frameId);

    QVector<RobotArmFrameEntry> entriesByKind(RobotArmFrameKind kind) const;

    const RobotArmFrameEntry* findEntry(const QString& frameId) const;
    RobotArmFrameEntry* findEntry(const QString& frameId);

    int nextControllerIndex(RobotArmFrameKind kind) const;

    bool addEntry(const RobotArmFrameEntry& entry, QString* outError = nullptr);
    bool removeEntry(const QString& frameId, QString* outError = nullptr);

private:
    void ensureDefaults();

    QVector<RobotArmFrameEntry> entries_;
    QString activeUserFrameId_;
    QString activeToolFrameId_;
};

Q_DECLARE_METATYPE(RobotArmFrameEntry)
Q_DECLARE_METATYPE(RobotArmFrameSet)

#endif // _ROBOTKINEMATICS_ARM_FRAME_SET_H_
