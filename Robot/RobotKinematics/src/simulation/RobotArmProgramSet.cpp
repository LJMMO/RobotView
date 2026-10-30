#include "simulation/RobotArmProgramSet.h"

#include <QUuid>

QString RobotArmProgramSet::mainProgramId()
{
    return QStringLiteral("main");
}

RobotArmProgramSet RobotArmProgramSet::createDefault()
{
    RobotArmProgramSet set;
    set.ensureMainProgram();
    set.activeProgramId_ = mainProgramId();
    return set;
}

void RobotArmProgramSet::ensureMainProgram()
{
    for (const RobotArmProgramEntry& entry : programs_)
    {
        if (entry.id == mainProgramId())
        {
            return;
        }
    }

    RobotArmProgramEntry mainEntry;
    mainEntry.id = mainProgramId();
    mainEntry.name = QStringLiteral("主程序");
    mainEntry.isMain = true;
    programs_.prepend(mainEntry);
}

void RobotArmProgramSet::setActiveProgramId(const QString& programId)
{
    if (programId.isEmpty() || !findEntry(programId))
    {
        return;
    }
    activeProgramId_ = programId;
}

const RobotArmProgramEntry* RobotArmProgramSet::activeEntry() const
{
    return findEntry(activeProgramId_);
}

RobotArmProgramEntry* RobotArmProgramSet::activeEntry()
{
    return findEntry(activeProgramId_);
}

const RobotRobotProgram& RobotArmProgramSet::activeProgram() const
{
    static const RobotRobotProgram kEmpty{};
    const RobotArmProgramEntry* entry = activeEntry();
    return entry ? entry->program : kEmpty;
}

RobotRobotProgram& RobotArmProgramSet::activeProgram()
{
    ensureMainProgram();
    if (activeProgramId_.isEmpty())
    {
        activeProgramId_ = mainProgramId();
    }

    RobotArmProgramEntry* entry = activeEntry();
    if (!entry)
    {
        activeProgramId_ = mainProgramId();
        entry = activeEntry();
    }
    return entry->program;
}

RobotArmProgramEntry* RobotArmProgramSet::findEntry(const QString& programId)
{
    if (programId.isEmpty())
    {
        return nullptr;
    }
    for (RobotArmProgramEntry& entry : programs_)
    {
        if (entry.id == programId)
        {
            return &entry;
        }
    }
    return nullptr;
}

const RobotArmProgramEntry* RobotArmProgramSet::findEntry(const QString& programId) const
{
    if (programId.isEmpty())
    {
        return nullptr;
    }
    for (const RobotArmProgramEntry& entry : programs_)
    {
        if (entry.id == programId)
        {
            return &entry;
        }
    }
    return nullptr;
}

bool RobotArmProgramSet::addSubProgram(
    const QString& name,
    QString* outProgramId,
    QString* outError)
{
    ensureMainProgram();

    RobotArmProgramEntry entry;
    entry.id = QUuid::createUuid().toString(QUuid::WithoutBraces);
    entry.name = name.trimmed().isEmpty()
        ? QStringLiteral("子程序 %1").arg(programs_.size())
        : name.trimmed();
    entry.isMain = false;
    programs_.append(entry);
    activeProgramId_ = entry.id;

    if (outProgramId)
    {
        *outProgramId = entry.id;
    }
    Q_UNUSED(outError);
    return true;
}

bool RobotArmProgramSet::removeProgram(const QString& programId, QString* outError)
{
    if (programId.isEmpty() || programId == mainProgramId())
    {
        if (outError)
        {
            *outError = QStringLiteral("不能删除主程序");
        }
        return false;
    }

    for (int index = 0; index < programs_.size(); ++index)
    {
        if (programs_[index].id != programId)
        {
            continue;
        }
        if (programs_[index].isMain)
        {
            if (outError)
            {
                *outError = QStringLiteral("不能删除主程序");
            }
            return false;
        }

        programs_.removeAt(index);
        if (activeProgramId_ == programId)
        {
            activeProgramId_ = mainProgramId();
        }
        return true;
    }

    if (outError)
    {
        *outError = QStringLiteral("未找到指定程序");
    }
    return false;
}
