#include "ui/RobotOsgModelPropertiesPanel.h"

#include "ui/properties/RobotEmptyPropertyPage.h"
#include "ui/properties/RobotFloorGridPropertyPage.h"
#include "ui/properties/RobotArmBasicPropertyPage.h"
#include "ui/properties/RobotArmFramePropertyPage.h"
#include "ui/properties/RobotCallInstructionPropertyPage.h"
#include "ui/properties/RobotFrameInstructionPropertyPage.h"
#include "ui/properties/RobotLogicInstructionPropertyPage.h"
#include "ui/properties/RobotSceneModelPropertyPage.h"

#include "device/RobotArmDevice.h"

#include <QLabel>
#include <QStackedWidget>
#include <QVBoxLayout>

RobotOsgModelPropertiesPanel::RobotOsgModelPropertiesPanel(QWidget* parent)
    : QWidget(parent)
{
    setupUi();
    clearSelection();
}

void RobotOsgModelPropertiesPanel::setupUi()
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(12, 12, 12, 12);
    rootLayout->setSpacing(10);

    titleLabel_ = new QLabel(tr("属性"));
    titleLabel_->setStyleSheet(QStringLiteral("font-size: 15px; font-weight: 600; color: #202124;"));
    rootLayout->addWidget(titleLabel_);

    pageStack_ = new QStackedWidget(this);
    emptyPage_ = new RobotEmptyPropertyPage(pageStack_);
    cadPage_ = new RobotCadModelPropertyPage(pageStack_);
    posePage_ = new RobotPoseWaypointPropertyPage(pageStack_);
    floorPage_ = new RobotFloorGridPropertyPage(pageStack_);
    logicPage_ = new RobotLogicInstructionPropertyPage(pageStack_);
    frameInstructionPage_ = new RobotFrameInstructionPropertyPage(pageStack_);
    armBasicPage_ = new RobotArmBasicPropertyPage(pageStack_);
    armFramePage_ = new RobotArmFramePropertyPage(pageStack_);
    callPage_ = new RobotCallInstructionPropertyPage(pageStack_);

    pageStack_->addWidget(emptyPage_);
    pageStack_->addWidget(cadPage_);
    pageStack_->addWidget(posePage_);
    pageStack_->addWidget(floorPage_);
    pageStack_->addWidget(logicPage_);
    pageStack_->addWidget(frameInstructionPage_);
    pageStack_->addWidget(armBasicPage_);
    pageStack_->addWidget(armFramePage_);
    pageStack_->addWidget(callPage_);
    rootLayout->addWidget(pageStack_, 1);

    connect(cadPage_, &RobotSceneModelPropertyPage::positionEdited,
            this, &RobotOsgModelPropertiesPanel::modelPositionEdited);
    connect(cadPage_, &RobotSceneModelPropertyPage::rotationEdited,
            this, &RobotOsgModelPropertiesPanel::modelRotationEdited);
    connect(posePage_, &RobotSceneModelPropertyPage::positionEdited,
            this, &RobotOsgModelPropertiesPanel::modelPositionEdited);
    connect(posePage_, &RobotSceneModelPropertyPage::rotationEdited,
            this, &RobotOsgModelPropertiesPanel::modelRotationEdited);
    connect(floorPage_, &RobotFloorGridPropertyPage::floorGridEdited,
            this, &RobotOsgModelPropertiesPanel::worldFloorGridEdited);
    connect(logicPage_, &RobotLogicInstructionPropertyPage::instructionEdited,
            this, &RobotOsgModelPropertiesPanel::logicInstructionEdited);
    connect(frameInstructionPage_, &RobotFrameInstructionPropertyPage::instructionEdited,
            this, &RobotOsgModelPropertiesPanel::frameInstructionEdited);
    connect(armFramePage_, &RobotArmFramePropertyPage::frameEdited,
            this, &RobotOsgModelPropertiesPanel::armFrameEdited);
    connect(callPage_, &RobotCallInstructionPropertyPage::instructionEdited,
            this, &RobotOsgModelPropertiesPanel::callInstructionEdited);
}

void RobotOsgModelPropertiesPanel::activatePage(RobotPropertyPage* page)
{
    if (!page || !pageStack_)
    {
        return;
    }
    pageStack_->setCurrentWidget(page);
    titleLabel_->setText(page->title());
}

RobotSceneModelPropertyPage* RobotOsgModelPropertiesPanel::activeScenePage() const
{
    auto* current = pageStack_ ? pageStack_->currentWidget() : nullptr;
    if (current == cadPage_)
    {
        return cadPage_;
    }
    if (current == posePage_)
    {
        return posePage_;
    }
    return nullptr;
}

void RobotOsgModelPropertiesPanel::showModel(const RobotOsgModelInfo& info)
{
    if (!info.isValid())
    {
        clearSelection();
        return;
    }

    RobotSceneModelPropertyPage* page = (info.kind == RobotOsgModelKind::PoseWaypoint)
        ? static_cast<RobotSceneModelPropertyPage*>(posePage_)
        : static_cast<RobotSceneModelPropertyPage*>(cadPage_);
    activatePage(page);
    page->load(info);
}

void RobotOsgModelPropertiesPanel::updateTransform(const RobotOsgModelInfo& info)
{
    if (!info.isValid())
    {
        return;
    }
    if (auto* page = activeScenePage())
    {
        page->updateTransform(info);
    }
}

void RobotOsgModelPropertiesPanel::showWorldFloorGrid(const RobotWorldFloorGridParams& params)
{
    activatePage(floorPage_);
    floorPage_->load(params);
}

void RobotOsgModelPropertiesPanel::showLogicInstruction(
    int index,
    const RobotMotionInstruction& instruction)
{
    if (index < 0 || !robotInstructionIsLogic(instruction.type) ||
        instruction.type == RobotMotionInstructionType::SetUserFrame ||
        instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        clearSelection();
        return;
    }
    activatePage(logicPage_);
    logicPage_->load(index, instruction);
    titleLabel_->setText(logicPage_->title());
}

void RobotOsgModelPropertiesPanel::showFrameInstruction(
    int index,
    const RobotMotionInstruction& instruction,
    const RobotArmFrameSet& frameSet)
{
    if (index < 0 ||
        (instruction.type != RobotMotionInstructionType::SetUserFrame &&
         instruction.type != RobotMotionInstructionType::SetToolFrame))
    {
        clearSelection();
        return;
    }
    activatePage(frameInstructionPage_);
    frameInstructionPage_->load(index, instruction, frameSet);
    titleLabel_->setText(frameInstructionPage_->title());
}

void RobotOsgModelPropertiesPanel::showArmBasic(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm)
    {
        clearSelection();
        return;
    }
    activatePage(armBasicPage_);
    armBasicPage_->load(arm);
    titleLabel_->setText(armBasicPage_->title());
}

void RobotOsgModelPropertiesPanel::refreshArmBasic(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (!arm || !armBasicPage_)
    {
        return;
    }
    if (pageStack_->currentWidget() == armBasicPage_)
    {
        armBasicPage_->load(arm);
        titleLabel_->setText(armBasicPage_->title());
    }
}

void RobotOsgModelPropertiesPanel::updateArmBasicEndEffector(const Pose6d& poseMeters)
{
    if (armBasicPage_)
    {
        armBasicPage_->updateEndEffector(poseMeters);
    }
}

void RobotOsgModelPropertiesPanel::showArmFrame(const RobotArmFrameEntry& entry)
{
    if (entry.id.isEmpty())
    {
        clearSelection();
        return;
    }
    activatePage(armFramePage_);
    armFramePage_->load(entry);
    titleLabel_->setText(armFramePage_->title());
}

void RobotOsgModelPropertiesPanel::showCallInstruction(
    int index,
    const RobotMotionInstruction& instruction,
    const QStringList& programIds,
    const QStringList& programNames)
{
    if (index < 0 || instruction.type != RobotMotionInstructionType::Call)
    {
        clearSelection();
        return;
    }
    activatePage(callPage_);
    callPage_->load(index, instruction, programIds, programNames);
    titleLabel_->setText(callPage_->title());
}

void RobotOsgModelPropertiesPanel::clearSelection()
{
    if (cadPage_)
    {
        cadPage_->clear();
    }
    if (posePage_)
    {
        posePage_->clear();
    }
    if (floorPage_)
    {
        floorPage_->clear();
    }
    if (logicPage_)
    {
        logicPage_->clear();
    }
    if (callPage_)
    {
        callPage_->clear();
    }
    if (frameInstructionPage_)
    {
        frameInstructionPage_->clear();
    }
    if (armBasicPage_)
    {
        armBasicPage_->clear();
    }
    if (armFramePage_)
    {
        armFramePage_->clear();
    }
    activatePage(emptyPage_);
}
