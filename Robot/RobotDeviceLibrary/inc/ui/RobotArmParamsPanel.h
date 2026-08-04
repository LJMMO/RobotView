#ifndef _ROBOTDEVICELIBRARY_ARM_PARAMS_PANEL_H_
#define _ROBOTDEVICELIBRARY_ARM_PARAMS_PANEL_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "simulation/RobotMotionInstruction.h"
#include "simulation/RobotMotionInstructionType.h"
#include "simulation/RobotRobotProgram.h"

#include <QWidget>
#include <memory>
#include <vector>

class QComboBox;
class QFrame;
class QHBoxLayout;
class QLabel;
class QPushButton;
class QSlider;
class QTabWidget;
class QTreeWidget;
class QTreeWidgetItem;
class QVBoxLayout;
class ROBOTDEVICELIBRARY_API RobotArmDevice;
class ROBOTDEVICELIBRARY_API RobotProgramSimulator;

class ROBOTDEVICELIBRARY_API RobotArmParamsPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotArmParamsPanel(QWidget* parent = nullptr);

    void bindArm(const std::shared_ptr<RobotArmDevice>& arm);
    void clearArm();
    void refreshFromArm();
    /// 用给定程序（通常来自数据管理器）启动 RobWork 仿真。
    void playProgram(const RobotRobotProgram& program);
    /// 恢复程序列表（不重建三维点位；点位应已在场景中）。
    void restoreProgram(const RobotRobotProgram& program);
    const RobotRobotProgram& program() const { return program_; }
    /// 罗盘/属性改轨迹点后：写回对应指令 target/via，并同步仿真与数据管理器。
    void applyPoseWaypointTransform(
        const QString& id,
        const Pose6d& poseMeters,
        const QString& armId);
    /// 三维场景选中轨迹点时，在程序树中高亮对应节点。
    void highlightPoseWaypoint(const QString& id);
    /// 左侧属性页编辑逻辑指令后回写。
    void applyLogicInstructionEdit(int index, const RobotMotionInstruction& instruction);
    /// 批量追加 LIN（基座系 Pose6d，m + °），并创建三维轨迹点。
    int appendLinearPoses(const std::vector<Pose6d>& posesMeters);

public slots:
    void onProgramPlayClicked();
    void onProgramPauseClicked();
    void onProgramStopClicked();

signals:
    void armChanged();
    void simulationStateChanged(bool playing);
    /// 清空三维视口中的末端仿真轨迹（播放开始 / 重置）。
    void simulationTrajectoryCleared();
    void programChanged(const RobotRobotProgram& program);
    void playFromDataManagerRequested();
    // poseMeters：机械臂基座坐标系下的末端位姿（m + °），与指令 target 一致。
    void poseWaypointAdded(
        const QString& id,
        const QString& name,
        const Pose6d& poseMeters,
        const QString& armId);
    void poseWaypointRemoved(const QString& id);
    /// 程序树点击轨迹点时，请求三维视口选中该点。
    void poseWaypointActivateRequested(const QString& id);
    /// 程序树选中逻辑指令：请求左侧属性停靠框显示其属性。
    void logicInstructionActivateRequested(int index, const RobotMotionInstruction& instruction);

private slots:
    void onJointSliderChanged(int value);
    void onInstructionCategoryChanged(int index);
    void onInstructionToolClicked();
    void onProgramListContextMenu(const QPoint& position);
    void onRemoveSelectedInstruction();
    void onClearInstructions();
    void onProgramTreeItemClicked(QTreeWidgetItem* item, int column);
    void onProgramSimulatorUpdated();
    void onProgramInstructionIndexChanged(int index);

private:
    void clearJointControlsLayout();
    void rebuildJointControls();
    void updateEndEffectorLabels();
    void refreshInstructionLists();
    void syncProgramToSimulator();
    void notifyProgramChanged();
    void rebuildInstructionPalette();
    void addInstructionOfType(RobotMotionInstructionType type);
    void removeInstructionAt(int index);
    void removeWaypointForInstruction(const RobotMotionInstruction& instruction);
    /// 运动指令公用点位显示（与 PTP 相同的三轴点位）。
    void attachInstructionPoseWaypoints(RobotMotionInstruction& instruction);
    void activateInstructionProperties(int instructionIndex);
    Pose6d currentEndEffectorPose() const;
    QString formatInstructionSummary(const RobotMotionInstruction& instruction, int index) const;
    QString formatViaSummary(const RobotMotionInstruction& instruction) const;
    int instructionIndexFromItem(const QTreeWidgetItem* item) const;
    QTreeWidgetItem* findItemBySceneObjectId(const QString& id) const;
    double sliderToJointRadians(int sliderValue, int jointIndex) const;
    int jointRadiansToSlider(double radians, int jointIndex) const;

    std::shared_ptr<RobotArmDevice> arm_;
    RobotProgramSimulator* programSimulator_ = nullptr;
    RobotRobotProgram program_;
    QLabel* titleLabel_ = nullptr;
    QLabel* endEffectorLabel_ = nullptr;
    QTabWidget* tabWidget_ = nullptr;
    QWidget* jointsPage_ = nullptr;
    QWidget* instructionPage_ = nullptr;
    QVBoxLayout* jointsLayout_ = nullptr;
    QTreeWidget* programTree_ = nullptr;
    QComboBox* instructionCategoryCombo_ = nullptr;
    QFrame* instructionPaletteFrame_ = nullptr;
    QHBoxLayout* instructionPaletteLayout_ = nullptr;
    QLabel* programStatusLabel_ = nullptr;
    int selectedInstructionIndex_ = -1;
    std::vector<QSlider*> jointSliders_;
    std::vector<QLabel*> jointValueLabels_;
};

#endif // _ROBOTDEVICELIBRARY_ARM_PARAMS_PANEL_H_
