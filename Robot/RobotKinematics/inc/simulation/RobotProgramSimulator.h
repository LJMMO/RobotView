#ifndef _ROBOTKINEMATICS_PROGRAM_SIMULATOR_H_
#define _ROBOTKINEMATICS_PROGRAM_SIMULATOR_H_
#include "RobotExport.h"

#include "simulation/RobotArmProgramSet.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotProgramFrameContext.h"
#include "simulation/RobotProgramTrajectory.h"
#include "simulation/RobotRobotProgram.h"

#include <QObject>
#include <QTimer>
#include <functional>
#include <memory>

class ROBOTKINEMATICS_API RobotArmDevice;

class ROBOTKINEMATICS_API RobotProgramSimulator : public QObject
{
    Q_OBJECT

public:
    explicit RobotProgramSimulator(QObject* parent = nullptr);

    void bindArm(const std::shared_ptr<RobotArmDevice>& arm);
    void setProgramSet(const RobotArmProgramSet& programSet);
    void setFrameSet(const RobotArmFrameSet& frameSet);
    void setProgram(const RobotRobotProgram& program);
    const RobotRobotProgram& program() const { return program_; }
    bool isPlaying() const { return playing_; }
    int currentInstructionIndex() const { return instructionIndex_; }

    /// 开始仿真；失败返回 false，并 emit playbackFailed。
    bool play();
    void pause();
    void setPlaybackSpeed(double speed);
    double playbackSpeed() const { return playbackSpeed_; }
    /// 停止仿真计时（不恢复关节）。
    void stop();
    /// 停止仿真并恢复到导入初始位姿。
    void reset();

    using LogicIoHandler = std::function<bool(
        RobotMotionInstructionType type,
        const RobotMotionInstruction& instruction)>;
    void setLogicIoHandler(LogicIoHandler handler);

signals:
    void armUpdated();
    void playbackFinished();
    void playbackFailed(const QString& reason);
    void statusMessage(const QString& message);
    void instructionIndexChanged(int index);
    void simulationProgramFocusChanged(const QString& programId);

private slots:
    void onTick();

private:
    struct CallReturnFrame
    {
        RobotRobotProgram program;
        int returnInstructionIndex = 0;
        QString callerProgramId;
    };

    void advanceInstruction();
    void emitCurrentState();
    bool prepareCurrentInstruction(QString* errorMessage);
    bool enterCalledProgram(const RobotMotionInstruction& instruction, QString* errorMessage);
    bool returnFromCalledProgram(QString* errorMessage);
    void stopPlayback();
    void failPlayback(const QString& reason);
    /// 笛卡尔路径 TCP 起点：上一条运动指令 target 的基座 TCP；若无则用当前 TCP。
    Pose6d resolveInstructionStartTcpInBase(int instructionIndex) const;
    Pose6d resolveFlangeGoalPose(
        const RobotMotionInstruction& instruction,
        const Pose6d& storedPose) const;
    Pose6d resolveInstructionStartFlangeInBase(int instructionIndex) const;
    bool verifyP2pTcpGoal(
        const RobotMotionInstruction& instruction,
        const std::vector<double>& qGoal,
        QString* errorMessage) const;
    bool finishOrReturnFromCall();

    LogicIoHandler logicIoHandler_;

    QString currentProgramId_;
    double playbackSpeed_ = 1.0;

    std::shared_ptr<RobotArmDevice> arm_;
    RobotArmProgramSet programSet_;
    RobotArmFrameSet frameSet_;
    RobotProgramFrameContext frameContext_;
    RobotRobotProgram program_;
    QVector<CallReturnFrame> callStack_;
    QTimer timer_;
    bool playing_ = false;
    int instructionIndex_ = 0;
    int elapsedMs_ = 0;
    /// 当前笛卡尔指令的基座 TCP 起点（LIN/CIRC 规划用）。
    Pose6d instructionStartTcpInBase_{};
    RobotProgramTrajectory activeTrajectory_;
};

#endif // _ROBOTKINEMATICS_PROGRAM_SIMULATOR_H_
