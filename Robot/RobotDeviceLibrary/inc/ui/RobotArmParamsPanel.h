#ifndef _ROBOTDEVICELIBRARY_ARM_PARAMS_PANEL_H_
#define _ROBOTDEVICELIBRARY_ARM_PARAMS_PANEL_H_
#include "RobotExport.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotArmProgramSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "simulation/RobotMotionInstructionType.h"
#include "simulation/RobotProgramNode.h"
#include "simulation/RobotRobotProgram.h"

#include "simulation/RobotProgramSimulator.h"

#include "ui/properties/RobotSharedPropertyPayloadTypes.h"

#include <QPoint>
#include <QVector>
#include <QWidget>

#include <chrono>
#include <memory>
#include <vector>

class QToolButton;
class QComboBox;
class QFrame;
class QGridLayout;
class QLabel;
class QPushButton;
class QSlider;
class QTabWidget;
class QStackedWidget;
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
    ~RobotArmParamsPanel() override;

    void applyTheme();
    void bindArm(const std::shared_ptr<RobotArmDevice>& arm);
    void clearArm();
    void refreshFromArm();
    void playProgram(const RobotArmProgramSet& programSet);
    void restoreProgram(const RobotRobotProgram& program);
    void restoreProgramSet(const RobotArmProgramSet& programSet);
    void restoreFrameSet(const RobotArmFrameSet& frameSet);
    void setLogicIoHandler(RobotProgramSimulator::LogicIoHandler handler);
    const RobotRobotProgram& program() const;
    const RobotArmProgramSet& programSet() const { return programSet_; }
    RobotArmFrameSet& frameSet() { return frameSet_; }
    const RobotArmFrameSet& frameSet() const { return frameSet_; }
    void applyPoseWaypointTransform(
        const QString& id,
        const Pose6d& poseMm,
        const QString& armId);
    RobotPoseWaypointData waypointDataForSceneId(const QString& id) const;
    void reinstatePoseWaypoint(const RobotPoseWaypointData& data);
    void removePoseWaypointBySceneId(const QString& id);
    void removePolishingTrajectory(const RobotPoseWaypointBatch& batch);
    void restorePolishingTrajectory(const RobotPoseWaypointBatch& batch);
    void highlightPoseWaypoint(const QString& id);
    void applyLogicInstructionEdit(int index, const RobotMotionInstruction& instruction);
    void applyFrameInstructionEdit(int index, const RobotMotionInstruction& instruction);
    void applyArmFrameEdit(const RobotArmFrameEntry& entry);
    void applyCallInstructionEdit(int index, const RobotMotionInstruction& instruction);
    int appendLinearPoses(const std::vector<Pose6d>& posesMm);
    int appendPolishingTrajectory(
        const std::vector<Pose6d>& approachMm,
        const std::vector<Pose6d>& machiningMm,
        const std::vector<Pose6d>& retractMm);
    void setPlaybackSpeed(double speed);
    void refreshActiveProgramWaypoints();
    void clearInstructionSelection();

public slots:
    void onProgramPlayClicked();
    void onProgramPauseClicked();
    void onProgramStopClicked();
    void addUserFrame();
    void addToolFrame();
    void removeSelectedUserFrame();
    void removeSelectedToolFrame();
    void selectUserFrame(const QString& frameId);
    void selectToolFrame(const QString& frameId);

signals:
    void armChanged();
    void simulationViewportUpdate(const std::shared_ptr<RobotArmDevice>& arm);
    void simulationStateChanged(bool playing);
    void simulationTrajectoryCleared();
    void programChanged(const RobotArmProgramSet& programSet);
    void frameSetChanged(const RobotArmFrameSet& frameSet);
    void playFromDataManagerRequested();
    void poseWaypointAdded(
        const QString& id,
        const QString& name,
        const Pose6d& poseMm,
        const QString& armId);
    void poseWaypointBatchAdded(const RobotPoseWaypointBatch& batch);
    void poseWaypointRemoved(const QString& id);
    void poseWaypointActivateRequested(const QString& id);
    void logicInstructionActivateRequested(int index, const RobotMotionInstruction& instruction);
    void frameInstructionActivateRequested(
        int index,
        const RobotMotionInstruction& instruction,
        const RobotArmFrameSet& frameSet);
    void armFrameActivateRequested(const RobotArmFrameEntry& entry);
    void callInstructionActivateRequested(
        int index,
        const RobotMotionInstruction& instruction,
        const QStringList& programIds,
        const QStringList& programNames);
    void instructionSelectionCleared();
    void exportProgramRequested();

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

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
    void onProgramTabChanged(int index);
    void onAddSubProgram();
    void onProgramTabCloseRequested(int index);
    void onProgramTabContextMenu(const QPoint& position);
    void onRenameGroupRequested();
    void onExportProgramClicked();
    void onSimulationProgramFocusChanged(const QString& programId);
    void onUserFrameComboChanged(int index);
    void onToolFrameComboChanged(int index);
    void onUserFrameVisibleToggled(bool checked);
    void onToolFrameVisibleToggled(bool checked);
    void updateArmContentVisibility();

private:
    RobotRobotProgram& currentProgram();
    const RobotRobotProgram& currentProgram() const;
    void clearJointControlsLayout();
    void rebuildJointControls();
    void refreshInstructionLists();
    void refreshFrameCombos();
    void syncFrameVisibleButton(QToolButton* button, const RobotArmFrameEntry* entry);
    void setFrameVisible(RobotArmFrameKind kind, bool visible);
    void syncProgramToSimulator();
    void notifyProgramChanged();
    void notifyFrameSetChanged();
    void rebuildInstructionPalette();
    void rebuildProgramTabs();
    int programTabIndexForId(const QString& programId) const;
    QString programIdForTabIndex(int tabIndex) const;
    void switchToProgramTab(const QString& programId, bool refreshWaypoints);
    void renameProgramAtTab(int tabIndex);
    void removeWaypointsForProgram(const RobotRobotProgram& program);
    void emitWaypointsForProgram(const RobotRobotProgram& program);
    void addInstructionOfType(RobotMotionInstructionType type);
    void removeNodeAtPath(const QVector<int>& path);
    void removeWaypointsForNode(const RobotProgramNode& node);
    void removeInstructionAt(int index);
    void removeWaypointForInstruction(const RobotMotionInstruction& instruction);
    void attachInstructionPoseWaypoints(RobotMotionInstruction& instruction);
    RobotMotionInstruction makeLinearInstruction(const Pose6d& poseMm) const;
    void activateInstructionProperties(int instructionIndex);
    void buildProgramTreeItems(
        QTreeWidgetItem* parentItem,
        const QVector<RobotProgramNode>& nodes,
        const QVector<int>& parentPathPrefix);
    void renameGroupAtPath(const QVector<int>& path);
    QVector<int> nodePathFromItem(const QTreeWidgetItem* item) const;
    QTreeWidgetItem* findItemByFlatIndex(int flatIndex) const;
    QTreeWidgetItem* findItemByNodePath(const QVector<int>& path) const;
    bool dropTargetForPos(
        const QPoint& viewportPos,
        QVector<int>* outParentPath,
        int* outInsertIndex,
        bool* outDropInsideGroup) const;
    void startInstructionDrag(const QVector<int>& sourcePath);
    void finishInstructionDrop(const QVector<int>& sourcePath, const QPoint& viewportPos);
    void buildCallableProgramLists(QStringList* programIds, QStringList* programNames) const;
    Pose6d currentFlangePose() const;
    Pose6d currentTcpPoseInBase() const;
    Pose6d currentTcpTargetInUserFrame() const;
    Pose6d waypointDisplayPose(const RobotMotionInstruction& instruction, const Pose6d& storedPose) const;
    void stampMotionInstructionFrameContext(RobotMotionInstruction& instruction) const;
    void backfillMotionInstructionFramesForPlay(RobotMotionInstruction& instruction) const;
    void backfillFrameInstructionForPlay(RobotMotionInstruction& instruction) const;
    Pose6d waypointStoredPoseFromDisplay(const Pose6d& displayPose) const;
    QString formatInstructionSummary(const RobotMotionInstruction& instruction, int displayNumber) const;
    QString formatGroupSummary(const QString& groupName, int displayNumber) const;
    QString formatViaSummary(const RobotMotionInstruction& instruction) const;
    int instructionIndexFromItem(const QTreeWidgetItem* item) const;
    QTreeWidgetItem* findItemBySceneObjectId(const QString& id) const;
    QTreeWidgetItem* findItemBySceneObjectIdRecursive(QTreeWidgetItem* item, const QString& id) const;
    QString formatFrameEntryLabel(const RobotArmFrameEntry& entry) const;
    double sliderToJointRadians(int sliderValue, int jointIndex) const;
    int jointRadiansToSlider(double radians, int jointIndex) const;

    std::shared_ptr<RobotArmDevice> arm_;
    RobotProgramSimulator* programSimulator_ = nullptr;
    std::chrono::steady_clock::time_point lastSimUiRefresh_{};
    RobotArmProgramSet programSet_;
    RobotArmFrameSet frameSet_;
    QStackedWidget* contentStack_ = nullptr;
    QWidget* emptyPage_ = nullptr;
    QWidget* contentPage_ = nullptr;
    QWidget* jointsPage_ = nullptr;
    QWidget* programPage_ = nullptr;
    QComboBox* userFrameCombo_ = nullptr;
    QComboBox* toolFrameCombo_ = nullptr;
    QToolButton* userFrameVisibleButton_ = nullptr;
    QToolButton* toolFrameVisibleButton_ = nullptr;
    QTabWidget* bottomTabWidget_ = nullptr;
    QVBoxLayout* jointsLayout_ = nullptr;
    QTabWidget* programTabs_ = nullptr;
    QTreeWidget* programTree_ = nullptr;
    QComboBox* instructionCategoryCombo_ = nullptr;
    QFrame* instructionPaletteFrame_ = nullptr;
    QGridLayout* instructionPaletteLayout_ = nullptr;
    QLabel* programStatusLabel_ = nullptr;
    int selectedInstructionIndex_ = -1;
    QString selectedFrameId_;
    QVector<int> selectedNodePath_;
    QVector<int> renameGroupPath_;
    bool switchingProgramTab_ = false;
    QPoint dragStartPos_;
    QVector<int> dragSourcePath_;
    std::vector<QSlider*> jointSliders_;
    std::vector<QLabel*> jointValueLabels_;
};

#endif // _ROBOTDEVICELIBRARY_ARM_PARAMS_PANEL_H_
