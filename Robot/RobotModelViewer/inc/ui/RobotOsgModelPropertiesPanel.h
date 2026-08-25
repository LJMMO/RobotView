#ifndef _ROBOTVIEW_OSG_MODEL_PROPERTIES_PANEL_H_
#define _ROBOTVIEW_OSG_MODEL_PROPERTIES_PANEL_H_
#include "RobotExport.h"

#include "model/RobotWorldFloorGrid.h"
#include "core/RobotTypes.h"
#include "simulation/RobotArmFrameSet.h"
#include "simulation/RobotMotionInstruction.h"
#include "simulation/RobotMotionInstructionType.h"
#include "ui/osg/RobotOsgModelInfo.h"

#include <QWidget>

#include <memory>

class QLabel;
class QStackedWidget;
class RobotCadModelPropertyPage;
class RobotEmptyPropertyPage;
class RobotFloorGridPropertyPage;
class RobotArmBasicPropertyPage;
class RobotArmFramePropertyPage;
class RobotCallInstructionPropertyPage;
class RobotFrameInstructionPropertyPage;
class RobotLogicInstructionPropertyPage;
class RobotPoseWaypointPropertyPage;
class RobotPropertyPage;
class RobotSceneModelPropertyPage;

/// 左侧「属性」停靠面板宿主：所有对象属性页统一在此切换（含逻辑指令）。
class ROBOTMODELVIEWER_API RobotOsgModelPropertiesPanel : public QWidget
{
    Q_OBJECT

public:
    explicit RobotOsgModelPropertiesPanel(QWidget* parent = nullptr);

public slots:
    void showModel(const RobotOsgModelInfo& info);
    void updateTransform(const RobotOsgModelInfo& info);
    void showWorldFloorGrid(const RobotWorldFloorGridParams& params);
    void showLogicInstruction(int index, const RobotMotionInstruction& instruction);
    void showCallInstruction(
        int index,
        const RobotMotionInstruction& instruction,
        const QStringList& programIds,
        const QStringList& programNames);
    void showFrameInstruction(
        int index,
        const RobotMotionInstruction& instruction,
        const RobotArmFrameSet& frameSet);
    void showArmFrame(const RobotArmFrameEntry& entry);
    void showArmBasic(const std::shared_ptr<class ROBOTKINEMATICS_API RobotArmDevice>& arm);
    void refreshArmBasic(const std::shared_ptr<class ROBOTKINEMATICS_API RobotArmDevice>& arm);
    void updateArmBasicEndEffector(const Pose6d& poseMeters);
    void clearSelection();

signals:
    void modelPositionEdited(double x, double y, double z);
    void modelRotationEdited(double x, double y, double z);
    void worldFloorGridEdited(const RobotWorldFloorGridParams& params);
    void logicInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void callInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void frameInstructionEdited(int index, const RobotMotionInstruction& instruction);
    void armFrameEdited(const RobotArmFrameEntry& entry);

private:
    void setupUi();
    void activatePage(RobotPropertyPage* page);
    RobotSceneModelPropertyPage* activeScenePage() const;

    QLabel* titleLabel_ = nullptr;
    QStackedWidget* pageStack_ = nullptr;
    RobotEmptyPropertyPage* emptyPage_ = nullptr;
    RobotCadModelPropertyPage* cadPage_ = nullptr;
    RobotPoseWaypointPropertyPage* posePage_ = nullptr;
    RobotFloorGridPropertyPage* floorPage_ = nullptr;
    RobotLogicInstructionPropertyPage* logicPage_ = nullptr;
    RobotFrameInstructionPropertyPage* frameInstructionPage_ = nullptr;
    RobotArmBasicPropertyPage* armBasicPage_ = nullptr;
    RobotArmFramePropertyPage* armFramePage_ = nullptr;
    RobotCallInstructionPropertyPage* callPage_ = nullptr;
};

#endif // _ROBOTVIEW_OSG_MODEL_PROPERTIES_PANEL_H_
