#ifndef _ROBOTKINEMATICS_ARM_PROGRAM_SET_H_
#define _ROBOTKINEMATICS_ARM_PROGRAM_SET_H_
#include "RobotExport.h"

#include "simulation/RobotRobotProgram.h"

#include <QString>
#include <QVector>

struct ROBOTKINEMATICS_API RobotArmProgramEntry
{
    QString id;
    QString name;
    bool isMain = false;
    RobotRobotProgram program;
};

/// 单台机械臂下的主程序 + 子程序集合。
class ROBOTKINEMATICS_API RobotArmProgramSet
{
public:
    static QString mainProgramId();

    static RobotArmProgramSet createDefault();

    const QVector<RobotArmProgramEntry>& programs() const { return programs_; }
    QVector<RobotArmProgramEntry>& programs() { return programs_; }

    QString activeProgramId() const { return activeProgramId_; }
    void setActiveProgramId(const QString& programId);

    const RobotArmProgramEntry* activeEntry() const;
    RobotArmProgramEntry* activeEntry();

    const RobotRobotProgram& activeProgram() const;
    RobotRobotProgram& activeProgram();

    RobotArmProgramEntry* findEntry(const QString& programId);
    const RobotArmProgramEntry* findEntry(const QString& programId) const;

    /// 新增子程序；id 为空时内部生成 UUID。
    bool addSubProgram(const QString& name, QString* outProgramId = nullptr, QString* outError = nullptr);

    /// 删除子程序（不可删除主程序）。
    bool removeProgram(const QString& programId, QString* outError = nullptr);

    int programCount() const { return programs_.size(); }

private:
    void ensureMainProgram();

    QVector<RobotArmProgramEntry> programs_;
    QString activeProgramId_;
};

#endif // _ROBOTKINEMATICS_ARM_PROGRAM_SET_H_
