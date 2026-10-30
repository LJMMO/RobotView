#include "RobotApplicationState.h"

RobotArmProgramSet RobotApplicationState::programSet(const QString& armId) const
{
    return programSetsByArmId_.value(armId, RobotArmProgramSet::createDefault());
}

RobotArmProgramSet& RobotApplicationState::programSetRef(const QString& armId)
{
    ensureArmData(armId);
    return programSetsByArmId_[armId];
}

RobotArmFrameSet RobotApplicationState::frameSet(const QString& armId) const
{
    return frameSetsByArmId_.value(armId, RobotArmFrameSet::createDefault());
}

RobotArmFrameSet& RobotApplicationState::frameSetRef(const QString& armId)
{
    ensureArmData(armId);
    return frameSetsByArmId_[armId];
}

void RobotApplicationState::ensureArmData(const QString& armId)
{
    if (armId.isEmpty())
    {
        return;
    }
    if (!programSetsByArmId_.contains(armId))
    {
        programSetsByArmId_.insert(armId, RobotArmProgramSet::createDefault());
    }
    if (!frameSetsByArmId_.contains(armId))
    {
        frameSetsByArmId_.insert(armId, RobotArmFrameSet::createDefault());
    }
}

void RobotApplicationState::removeArmData(const QString& armId)
{
    programSetsByArmId_.remove(armId);
    frameSetsByArmId_.remove(armId);
    if (activeArmId_ == armId)
    {
        activeArmId_.clear();
    }
}

void RobotApplicationState::clear()
{
    deviceRegistry_.clear();
    signalGraph_ = RobotSignalGraph();
    activeArmId_.clear();
    programSetsByArmId_.clear();
    frameSetsByArmId_.clear();
}
