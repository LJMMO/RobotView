#include "ui/RobotOsgModelPropertiesPanel.h"

#include "ui/properties/RobotEmptyPropertyPage.h"
#include "ui/properties/RobotFloorGridPropertyPage.h"
#include "ui/properties/RobotLogicInstructionPropertyPage.h"
#include "ui/properties/RobotSceneModelPropertyPage.h"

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

    pageStack_->addWidget(emptyPage_);
    pageStack_->addWidget(cadPage_);
    pageStack_->addWidget(posePage_);
    pageStack_->addWidget(floorPage_);
    pageStack_->addWidget(logicPage_);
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
    if (index < 0 || !robotInstructionIsLogic(instruction.type))
    {
        clearSelection();
        return;
    }
    activatePage(logicPage_);
    logicPage_->load(index, instruction);
    titleLabel_->setText(logicPage_->title());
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
    activatePage(emptyPage_);
}
