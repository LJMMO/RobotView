#ifndef _ROBOTKINEMATICS_PROGRAM_SIMULATOR_H_
#define _ROBOTKINEMATICS_PROGRAM_SIMULATOR_H_
#include "RobotExport.h"

#include "simulation/RobotProgramTrajectory.h"
#include "simulation/RobotRobotProgram.h"

#include <QObject>
#include <QTimer>
#include <memory>

class ROBOTKINEMATICS_API RobotArmDevice;

class ROBOTKINEMATICS_API RobotProgramSimulator : public QObject
{
    Q_OBJECT

public:
    explicit RobotProgramSimulator(QObject* parent = nullptr);

    void bindArm(const std::shared_ptr<RobotArmDevice>& arm);
    void setProgram(const RobotRobotProgram& program);
    const RobotRobotProgram& program() const { return program_; }
    bool isPlaying() const { return playing_; }
    int currentInstructionIndex() const { return instructionIndex_; }

    /// 开始仿真；失败返回 false，并 emit playbackFailed。
    bool play();
    void pause();
    /// 停止仿真计时（不恢复关节）。
    void stop();
    /// 停止仿真并恢复到导入初始位姿。
    void reset();

signals:
    void armUpdated();
    void playbackFinished();
    void playbackFailed(const QString& reason);
    void statusMessage(const QString& message);
    void instructionIndexChanged(int index);

private slots:
    void onTick();

private:
    void advanceInstruction();
    void emitCurrentState();
    bool prepareCurrentInstruction(QString* errorMessage);
    void stopPlayback();
    void failPlayback(const QString& reason);
    /// 笛卡尔路径起点：上一条运动指令的 target；若无则用当前末端位姿。
    Pose6d resolveInstructionStartPose(int instructionIndex) const;

    std::shared_ptr<RobotArmDevice> arm_;
    RobotRobotProgram program_;
    QTimer timer_;
    bool playing_ = false;
    int instructionIndex_ = 0;
    int elapsedMs_ = 0;
    Pose6d instructionStartPose_{};
    RobotProgramTrajectory activeTrajectory_;
};

#endif // _ROBOTKINEMATICS_PROGRAM_SIMULATOR_H_
