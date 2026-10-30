#include "ui/RobotArmParamsPanel.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "device/RobotArmDevice.h"
#include "io/RobotAppLogger.h"
#include "ui/RobotAppTheme.h"
#include "simulation/RobotArmFrameKinematics.h"
#include "simulation/RobotProgramFrameContext.h"
#include "simulation/RobotProgramSimulator.h"

#include <QComboBox>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QIcon>
#include <QLabel>
#include <QInputDialog>
#include <QLineEdit>
#include <QGroupBox>
#include <QListWidget>
#include <QStackedWidget>
#include <QMenu>
#include <QSet>
#include <QAction>
#include <QDrag>
#include <QDropEvent>
#include <QDragEnterEvent>
#include <QDragMoveEvent>
#include <QMimeData>
#include <QMouseEvent>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPushButton>
#include <QSlider>
#include <QSignalBlocker>
#include <QTabBar>
#include <QTabWidget>
#include <QToolButton>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QSet>
#include <QUuid>
#include <QVariant>
#include <QVBoxLayout>

#include <functional>
#include <cmath>

namespace
{
    constexpr int kSliderScale = 1000;
    constexpr int kFrameControlButtonSize = 22;
    constexpr int kInstructionIconDrawSize = 48;
    constexpr int kInstructionIconSize = 32;
    constexpr int kInstructionPaletteColumns = 3;
    constexpr int kInstructionButtonWidth = 68;
    constexpr int kInstructionButtonHeight = 56;
    constexpr double kArcViaOffsetMm = 20.0;
    constexpr double kArcMinChordMm = 10.0;
    constexpr double kArcDefaultChordMm = 50.0;
    constexpr int kRoleInstructionIndex = Qt::UserRole;
    constexpr int kRolePointRole = Qt::UserRole + 1;
    constexpr int kRoleSceneObjectId = Qt::UserRole + 2;
    constexpr int kRoleNodePath = Qt::UserRole + 3;
    constexpr int kRoleIsGroup = Qt::UserRole + 4;
    constexpr int kDragThreshold = 8;
    constexpr const char* kNodePathMime = "application/x-robot-program-node-path";
    const char* kPointRoleTarget = "target";
    const char* kPointRoleVia = "via";
    const char* kPointRoleLogic = "logic";
    const char* kPointRoleCall = "call";

    QToolButton* makeCompactFrameToolButton(QWidget* parent, const QString& text, const QString& tooltip)
    {
        auto* button = new QToolButton(parent);
        button->setText(text);
        button->setToolTip(tooltip);
        button->setAutoRaise(true);
        button->setFixedSize(kFrameControlButtonSize, kFrameControlButtonSize);
        return button;
    }

    QWidget* buildFrameSelectorRow(
        QWidget* parent,
        QComboBox* combo,
        QToolButton** outVisibleButton,
        QToolButton* addButton,
        QToolButton* removeButton)
    {
        auto* row = new QWidget(parent);
        auto* rowLayout = new QHBoxLayout(row);
        rowLayout->setContentsMargins(0, 0, 0, 0);
        rowLayout->setSpacing(4);

        combo->setMinimumWidth(120);
        combo->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        rowLayout->addWidget(combo, 1);

        auto* controls = new QWidget(row);
        auto* controlsLayout = new QVBoxLayout(controls);
        controlsLayout->setContentsMargins(0, 0, 0, 0);
        controlsLayout->setSpacing(2);

        *outVisibleButton = makeCompactFrameToolButton(controls, QStringLiteral("👁"), QString());
        (*outVisibleButton)->setCheckable(true);
        (*outVisibleButton)->setChecked(true);
        controlsLayout->addWidget(*outVisibleButton);
        controlsLayout->addWidget(addButton);
        controlsLayout->addWidget(removeButton);
        rowLayout->addWidget(controls, 0, Qt::AlignTop);

        return row;
    }

    QPixmap makeInstructionIcon(RobotMotionInstructionType type)
    {
        QPixmap pixmap(kInstructionIconDrawSize, kInstructionIconDrawSize);
        pixmap.fill(Qt::transparent);

        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing, true);

        const QRectF bounds(
            4.0,
            4.0,
            kInstructionIconDrawSize - 8.0,
            kInstructionIconDrawSize - 8.0);
        const bool dark = RobotAppTheme::currentTheme() == RobotAppTheme::ThemeId::Black;
        const QColor cardFill = dark ? QColor(42, 42, 42) : QColor(236, 240, 245);
        const QColor cardBorder = dark ? QColor(60, 60, 60) : QColor(170, 178, 188);
        const QColor strokeColor = dark ? QColor(232, 234, 237) : QColor(55, 72, 96);
        painter.setBrush(cardFill);
        painter.setPen(QPen(cardBorder, 1.2));
        painter.drawRoundedRect(bounds, 8.0, 8.0);

        QPen stroke(strokeColor, 2.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
        painter.setPen(stroke);
        painter.setBrush(Qt::NoBrush);

        switch (type)
        {
        case RobotMotionInstructionType::P2P:
        {
            painter.setBrush(strokeColor);
            painter.drawEllipse(QPointF(14.0, 34.0), 3.2, 3.2);
            painter.drawEllipse(QPointF(34.0, 14.0), 3.2, 3.2);
            painter.setBrush(Qt::NoBrush);
            QPainterPath path;
            path.moveTo(16.0, 32.0);
            path.cubicTo(18.0, 18.0, 30.0, 30.0, 32.0, 16.0);
            painter.drawPath(path);
            painter.drawLine(QPointF(28.0, 14.0), QPointF(34.0, 14.0));
            painter.drawLine(QPointF(34.0, 14.0), QPointF(32.0, 20.0));
            break;
        }
        case RobotMotionInstructionType::Linear:
        {
            painter.drawLine(QPointF(12.0, 36.0), QPointF(36.0, 12.0));
            painter.drawLine(QPointF(30.0, 12.0), QPointF(36.0, 12.0));
            painter.drawLine(QPointF(36.0, 12.0), QPointF(36.0, 18.0));
            break;
        }
        case RobotMotionInstructionType::Circular:
        {
            QPainterPath arc;
            arc.moveTo(12.0, 34.0);
            arc.quadTo(24.0, 8.0, 36.0, 34.0);
            painter.drawPath(arc);
            painter.drawLine(QPointF(32.0, 30.0), QPointF(36.0, 34.0));
            painter.drawLine(QPointF(36.0, 34.0), QPointF(30.0, 34.0));
            break;
        }
        case RobotMotionInstructionType::Wait:
        {
            QPainterPath hourglass;
            hourglass.moveTo(16.0, 12.0);
            hourglass.lineTo(32.0, 12.0);
            hourglass.lineTo(24.0, 24.0);
            hourglass.lineTo(32.0, 36.0);
            hourglass.lineTo(16.0, 36.0);
            hourglass.lineTo(24.0, 24.0);
            hourglass.closeSubpath();
            painter.drawPath(hourglass);
            break;
        }
        case RobotMotionInstructionType::On:
        {
            painter.drawEllipse(QRectF(14.0, 14.0, 20.0, 20.0));
            painter.drawLine(QPointF(24.0, 12.0), QPointF(24.0, 20.0));
            break;
        }
        case RobotMotionInstructionType::Off:
        {
            painter.drawEllipse(QRectF(14.0, 14.0, 20.0, 20.0));
            painter.drawLine(QPointF(18.0, 18.0), QPointF(30.0, 30.0));
            painter.drawLine(QPointF(30.0, 18.0), QPointF(18.0, 30.0));
            break;
        }
        case RobotMotionInstructionType::Set:
        {
            painter.drawRect(QRectF(14.0, 16.0, 20.0, 16.0));
            painter.drawLine(QPointF(18.0, 24.0), QPointF(30.0, 24.0));
            painter.drawLine(QPointF(26.0, 20.0), QPointF(30.0, 24.0));
            painter.drawLine(QPointF(26.0, 28.0), QPointF(30.0, 24.0));
            break;
        }
        case RobotMotionInstructionType::Call:
        {
            QPainterPath arrow;
            arrow.moveTo(14.0, 24.0);
            arrow.lineTo(28.0, 24.0);
            arrow.lineTo(24.0, 18.0);
            arrow.moveTo(28.0, 24.0);
            arrow.lineTo(24.0, 30.0);
            painter.drawPath(arrow);
            painter.drawRect(QRectF(14.0, 12.0, 16.0, 8.0));
            break;
        }
        case RobotMotionInstructionType::Group:
        {
            painter.setBrush(QColor(245, 210, 120));
            painter.drawRoundedRect(QRectF(12.0, 16.0, 24.0, 18.0), 3.0, 3.0);
            painter.setBrush(QColor(245, 210, 120));
            painter.drawRoundedRect(QRectF(10.0, 12.0, 28.0, 8.0), 2.0, 2.0);
            break;
        }
        case RobotMotionInstructionType::SetUserFrame:
        {
            painter.drawRect(QRectF(12.0, 12.0, 24.0, 24.0));
            painter.drawLine(QPointF(24.0, 12.0), QPointF(24.0, 36.0));
            painter.drawLine(QPointF(12.0, 24.0), QPointF(36.0, 24.0));
            break;
        }
        case RobotMotionInstructionType::SetToolFrame:
        {
            painter.drawEllipse(QRectF(14.0, 14.0, 20.0, 20.0));
            painter.drawLine(QPointF(24.0, 14.0), QPointF(24.0, 34.0));
            painter.drawLine(QPointF(14.0, 24.0), QPointF(34.0, 24.0));
            break;
        }
        }

        return pixmap;
    }

    QString instructionDescription(RobotMotionInstructionType type)
    {
        switch (type)
        {
        case RobotMotionInstructionType::P2P:
            return QStringLiteral("RobWork 点到点");
        case RobotMotionInstructionType::Linear:
            return QStringLiteral("RobWork 笛卡尔直线");
        case RobotMotionInstructionType::Circular:
            return QStringLiteral("RobWork 三点圆弧");
        case RobotMotionInstructionType::Wait:
            return QStringLiteral("RobWork 等待（Action User）");
        case RobotMotionInstructionType::On:
            return QStringLiteral("RobWork 信号打开");
        case RobotMotionInstructionType::Off:
            return QStringLiteral("RobWork 信号关闭");
        case RobotMotionInstructionType::Set:
            return QStringLiteral("写入虚拟信号数值");
        case RobotMotionInstructionType::Call:
            return QStringLiteral("调用其它程序");
        case RobotMotionInstructionType::Group:
            return QStringLiteral("可嵌套指令分组");
        case RobotMotionInstructionType::SetUserFrame:
            return QStringLiteral("切换用户坐标系");
        case RobotMotionInstructionType::SetToolFrame:
            return QStringLiteral("切换工具坐标系");
        }
        return robotMotionInstructionTypeLabel(type);
    }
}

RobotArmParamsPanel::RobotArmParamsPanel(QWidget* parent)
    : QWidget(parent)
    , programSimulator_(new RobotProgramSimulator(this))
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    contentStack_ = new QStackedWidget(this);

    emptyPage_ = new QWidget(contentStack_);
    auto* emptyLayout = new QVBoxLayout(emptyPage_);
    emptyLayout->setContentsMargins(16, 24, 16, 16);
    auto* emptyLabel = new QLabel(tr("请先导入并选择机械臂"), emptyPage_);
    emptyLabel->setWordWrap(true);
    emptyLabel->setAlignment(Qt::AlignCenter);
    emptyLayout->addStretch(1);
    emptyLayout->addWidget(emptyLabel);
    emptyLayout->addStretch(2);

    contentPage_ = new QWidget(contentStack_);
    auto* contentLayout = new QVBoxLayout(contentPage_);
    contentLayout->setContentsMargins(8, 8, 8, 8);
    contentLayout->setSpacing(8);

    auto* frameGroup = new QGroupBox(tr("坐标系"), contentPage_);
    auto* frameForm = new QFormLayout(frameGroup);
    frameForm->setContentsMargins(8, 12, 8, 8);
    frameForm->setSpacing(8);
    frameForm->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);

    userFrameCombo_ = new QComboBox(frameGroup);
    auto* addUserFrameButton = makeCompactFrameToolButton(frameGroup, tr("＋"), tr("新建用户坐标系"));
    auto* removeUserFrameButton = makeCompactFrameToolButton(frameGroup, tr("－"), tr("删除当前用户坐标系"));
    auto* userFrameRow = buildFrameSelectorRow(
        frameGroup,
        userFrameCombo_,
        &userFrameVisibleButton_,
        addUserFrameButton,
        removeUserFrameButton);
    userFrameVisibleButton_->setToolTip(tr("显示/隐藏视口用户坐标系轴"));
    frameForm->addRow(tr("用户坐标系"), userFrameRow);

    toolFrameCombo_ = new QComboBox(frameGroup);
    auto* addToolFrameButton = makeCompactFrameToolButton(frameGroup, tr("＋"), tr("新建工具坐标系"));
    auto* removeToolFrameButton = makeCompactFrameToolButton(frameGroup, tr("－"), tr("删除当前工具坐标系"));
    auto* toolFrameRow = buildFrameSelectorRow(
        frameGroup,
        toolFrameCombo_,
        &toolFrameVisibleButton_,
        addToolFrameButton,
        removeToolFrameButton);
    toolFrameVisibleButton_->setToolTip(tr("显示/隐藏视口工具坐标系轴"));
    frameForm->addRow(tr("工具坐标系"), toolFrameRow);
    contentLayout->addWidget(frameGroup);

    auto* middleGroup = new QGroupBox(tr("指令"), contentPage_);
    auto* instructionLayout = new QVBoxLayout(middleGroup);
    instructionLayout->setContentsMargins(8, 12, 8, 8);
    instructionLayout->setSpacing(8);

    instructionCategoryCombo_ = new QComboBox(middleGroup);
    instructionCategoryCombo_->addItem(
        robotInstructionCategoryLabel(RobotInstructionCategory::Motion),
        static_cast<int>(RobotInstructionCategory::Motion));
    instructionCategoryCombo_->addItem(
        robotInstructionCategoryLabel(RobotInstructionCategory::Logic),
        static_cast<int>(RobotInstructionCategory::Logic));
    instructionCategoryCombo_->addItem(
        robotInstructionCategoryLabel(RobotInstructionCategory::General),
        static_cast<int>(RobotInstructionCategory::General));
    auto* categoryForm = new QFormLayout;
    categoryForm->addRow(tr("指令类型"), instructionCategoryCombo_);
    instructionLayout->addLayout(categoryForm);

    instructionPaletteFrame_ = new QFrame(middleGroup);
    instructionPaletteFrame_->setFrameShape(QFrame::StyledPanel);
    instructionPaletteFrame_->setObjectName(QStringLiteral("instructionPaletteFrame"));
    instructionPaletteLayout_ = new QGridLayout(instructionPaletteFrame_);
    instructionPaletteLayout_->setContentsMargins(6, 6, 6, 6);
    instructionPaletteLayout_->setHorizontalSpacing(6);
    instructionPaletteLayout_->setVerticalSpacing(6);
    instructionLayout->addWidget(instructionPaletteFrame_);

    contentLayout->addWidget(middleGroup);

    bottomTabWidget_ = new QTabWidget(contentPage_);

    jointsPage_ = new QWidget;
    jointsLayout_ = new QVBoxLayout(jointsPage_);
    jointsLayout_->setContentsMargins(4, 4, 4, 4);
    bottomTabWidget_->addTab(jointsPage_, tr("关节"));

    programPage_ = new QWidget;
    auto* programLayout = new QVBoxLayout(programPage_);
    programLayout->setContentsMargins(4, 4, 4, 4);
    programLayout->setSpacing(8);

    auto* programHeaderRow = new QHBoxLayout;
    auto* exportProgramButton = new QPushButton(tr("导出程序…"), programPage_);
    exportProgramButton->setToolTip(tr("将当前机械臂程序导出为控制器程序"));
    programHeaderRow->addStretch(1);
    programHeaderRow->addWidget(exportProgramButton);
    programLayout->addLayout(programHeaderRow);
    connect(exportProgramButton, &QPushButton::clicked, this, &RobotArmParamsPanel::onExportProgramClicked);

    programTabs_ = new QTabWidget(programPage_);
    programTabs_->setTabsClosable(true);
    programTabs_->tabBar()->setContextMenuPolicy(Qt::CustomContextMenu);
    programTabs_->tabBar()->setTabButton(0, QTabBar::RightSide, nullptr);
    programLayout->addWidget(programTabs_);

    auto* addProgramButton = new QToolButton;
    addProgramButton->setText(QStringLiteral("+"));
    addProgramButton->setToolTip(tr("添加子程序"));
    addProgramButton->setAutoRaise(true);
    programTabs_->setCornerWidget(addProgramButton, Qt::TopRightCorner);
    connect(addProgramButton, &QToolButton::clicked, this, &RobotArmParamsPanel::onAddSubProgram);
    connect(programTabs_, &QTabWidget::currentChanged, this, &RobotArmParamsPanel::onProgramTabChanged);
    connect(programTabs_, &QTabWidget::tabCloseRequested, this, &RobotArmParamsPanel::onProgramTabCloseRequested);
    connect(
        programTabs_->tabBar(),
        &QTabBar::customContextMenuRequested,
        this,
        &RobotArmParamsPanel::onProgramTabContextMenu);

    programTree_ = new QTreeWidget(programPage_);
    programTree_->setHeaderHidden(true);
    programTree_->setRootIsDecorated(true);
    programTree_->setUniformRowHeights(true);
    programTree_->setAnimated(true);
    programTree_->setExpandsOnDoubleClick(false);
    programTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    programTree_->setDragDropMode(QAbstractItemView::NoDragDrop);
    programTree_->viewport()->setAcceptDrops(true);
    programTree_->header()->setStretchLastSection(true);
    programLayout->addWidget(programTree_, 1);

    programStatusLabel_ = new QLabel(tr("就绪"), programPage_);
    programStatusLabel_->setWordWrap(true);
    programLayout->addWidget(programStatusLabel_);

    bottomTabWidget_->addTab(programPage_, tr("程序"));
    contentLayout->addWidget(bottomTabWidget_, 1);

    contentStack_->addWidget(emptyPage_);
    contentStack_->addWidget(contentPage_);
    layout->addWidget(contentStack_, 1);

    connect(addUserFrameButton, &QToolButton::clicked, this, &RobotArmParamsPanel::addUserFrame);
    connect(removeUserFrameButton, &QToolButton::clicked, this, &RobotArmParamsPanel::removeSelectedUserFrame);
    connect(addToolFrameButton, &QToolButton::clicked, this, &RobotArmParamsPanel::addToolFrame);
    connect(removeToolFrameButton, &QToolButton::clicked, this, &RobotArmParamsPanel::removeSelectedToolFrame);
    connect(
        userFrameVisibleButton_,
        &QToolButton::toggled,
        this,
        &RobotArmParamsPanel::onUserFrameVisibleToggled);
    connect(
        toolFrameVisibleButton_,
        &QToolButton::toggled,
        this,
        &RobotArmParamsPanel::onToolFrameVisibleToggled);
    connect(
        userFrameCombo_,
        QOverload<int>::of(&QComboBox::currentIndexChanged),
        this,
        &RobotArmParamsPanel::onUserFrameComboChanged);
    connect(
        toolFrameCombo_,
        QOverload<int>::of(&QComboBox::currentIndexChanged),
        this,
        &RobotArmParamsPanel::onToolFrameComboChanged);

    connect(
        instructionCategoryCombo_,
        QOverload<int>::of(&QComboBox::currentIndexChanged),
        this,
        &RobotArmParamsPanel::onInstructionCategoryChanged);
    connect(programTree_, &QTreeWidget::customContextMenuRequested, this, &RobotArmParamsPanel::onProgramListContextMenu);
    connect(programTree_, &QTreeWidget::itemClicked, this, &RobotArmParamsPanel::onProgramTreeItemClicked);
    programTree_->viewport()->installEventFilter(this);
    connect(programSimulator_, &RobotProgramSimulator::armUpdated, this, &RobotArmParamsPanel::onProgramSimulatorUpdated);
    connect(programSimulator_, &RobotProgramSimulator::statusMessage, this, [this](const QString& message) {
        programStatusLabel_->setText(message);
        if (message.startsWith(QStringLiteral("[Circular]")))
        {
            RV_LOG_INFO(message);
        }
    });
    connect(
        programSimulator_,
        &RobotProgramSimulator::instructionIndexChanged,
        this,
        &RobotArmParamsPanel::onProgramInstructionIndexChanged);
    connect(
        programSimulator_,
        &RobotProgramSimulator::simulationProgramFocusChanged,
        this,
        &RobotArmParamsPanel::onSimulationProgramFocusChanged);
    connect(programSimulator_, &RobotProgramSimulator::playbackFinished, this, [this]() {
        emit simulationStateChanged(false);
        if (arm_)
        {
            emit simulationViewportUpdate(arm_);
        }
        refreshFromArm();
        onProgramInstructionIndexChanged(-1);
    });
    connect(programSimulator_, &RobotProgramSimulator::playbackFailed, this, [this](const QString& reason) {
        emit simulationStateChanged(false);
        refreshFromArm();
        onProgramInstructionIndexChanged(-1);
        QMessageBox::warning(
            this,
            tr("仿真失败"),
            reason.isEmpty() ? tr("程序仿真失败") : reason);
    });

    applyTheme();
    programSet_ = RobotArmProgramSet::createDefault();
    frameSet_ = RobotArmFrameSet::createDefault();
    rebuildProgramTabs();
    refreshFrameCombos();
    updateArmContentVisibility();
}

RobotArmParamsPanel::~RobotArmParamsPanel() = default;

RobotRobotProgram& RobotArmParamsPanel::currentProgram()
{
    return programSet_.activeProgram();
}

const RobotRobotProgram& RobotArmParamsPanel::currentProgram() const
{
    return programSet_.activeProgram();
}

const RobotRobotProgram& RobotArmParamsPanel::program() const
{
    return currentProgram();
}

void RobotArmParamsPanel::bindArm(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (arm_ == arm)
    {
        refreshFromArm();
        updateArmContentVisibility();
        return;
    }

    for (const RobotArmProgramEntry& entry : programSet_.programs())
    {
        removeWaypointsForProgram(entry.program);
    }
    programSet_ = RobotArmProgramSet::createDefault();
    frameSet_ = RobotArmFrameSet::createDefault();
    rebuildProgramTabs();
    refreshFrameCombos();

    arm_ = arm;
    programSimulator_->bindArm(arm_);
    rebuildJointControls();
    refreshFromArm();
    updateArmContentVisibility();

    if (!arm_)
    {
        return;
    }
    if (arm_->hasRobWorkModel())
    {
        RV_LOG_INFO(QStringLiteral("[RobWork] URDF臂模型构建成功 | %1")
            .arg(arm_->robWorkModelStatus()));
    }
    else
    {
        RV_LOG_WARN(QStringLiteral("[RobWork] URDF臂模型构建未成功 | %1").arg(
            arm_->robWorkModelStatus().isEmpty()
                ? QStringLiteral("当前设备无 RobWork 模型")
                : arm_->robWorkModelStatus()));
    }
}

void RobotArmParamsPanel::restoreProgram(const RobotRobotProgram& program)
{
    selectedInstructionIndex_ = -1;
    selectedNodePath_.clear();
    currentProgram().clear();
    for (const RobotProgramNode& node : program.roots())
    {
        currentProgram().addRootNode(node);
    }
    syncProgramToSimulator();
    refreshInstructionLists();
}

void RobotArmParamsPanel::restoreProgramSet(const RobotArmProgramSet& programSet)
{
    selectedInstructionIndex_ = -1;
    programSet_ = programSet;
    if (!programSet_.findEntry(programSet_.activeProgramId()))
    {
        programSet_.setActiveProgramId(RobotArmProgramSet::mainProgramId());
    }
    rebuildProgramTabs();
    syncProgramToSimulator();
    refreshInstructionLists();
}

void RobotArmParamsPanel::applyPoseWaypointTransform(
    const QString& id,
    const Pose6d& poseMm,
    const QString& armId)
{
    if (!arm_ || id.isEmpty())
    {
        return;
    }
    if (!armId.isEmpty() && armId != arm_->id())
    {
        return;
    }

    bool changed = false;
    currentProgram().forEachInstructionNode([&](RobotMotionInstruction& instruction, const QVector<int>&) {
        if (instruction.sceneObjectId == id)
        {
            instruction.target = instruction.targetInUserFrame
                ? waypointStoredPoseFromDisplay(poseMm)
                : poseMm;
            changed = true;
        }
        if (instruction.viaSceneObjectId == id)
        {
            instruction.via = instruction.targetInUserFrame
                ? waypointStoredPoseFromDisplay(poseMm)
                : poseMm;
            changed = true;
        }
    });

    if (!changed)
    {
        return;
    }

    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

RobotPoseWaypointData RobotArmParamsPanel::waypointDataForSceneId(const QString& id) const
{
    RobotPoseWaypointData data;
    if (!arm_ || id.isEmpty())
    {
        return data;
    }

    currentProgram().forEachInstructionNode([&](const RobotMotionInstruction& instruction, const QVector<int>&) {
        if (!data.id.isEmpty())
        {
            return;
        }
        if (instruction.sceneObjectId == id)
        {
            data.id = id;
            data.name = instruction.name;
            data.poseMm = waypointDisplayPose(instruction, instruction.target);
            data.armId = arm_->id();
        }
        else if (instruction.viaSceneObjectId == id)
        {
            data.id = id;
            data.name = instruction.name + QStringLiteral("_via");
            data.poseMm = waypointDisplayPose(instruction, instruction.via);
            data.armId = arm_->id();
        }
    });
    return data;
}

void RobotArmParamsPanel::reinstatePoseWaypoint(const RobotPoseWaypointData& data)
{
    if (!arm_ || data.id.isEmpty())
    {
        return;
    }

    bool updated = false;
    currentProgram().forEachInstructionNode([&](RobotMotionInstruction& instruction, const QVector<int>&) {
        if (instruction.sceneObjectId == data.id)
        {
            instruction.target = instruction.targetInUserFrame
                ? waypointStoredPoseFromDisplay(data.poseMm)
                : data.poseMm;
            updated = true;
        }
        else if (instruction.viaSceneObjectId == data.id)
        {
            instruction.via = instruction.targetInUserFrame
                ? waypointStoredPoseFromDisplay(data.poseMm)
                : data.poseMm;
            updated = true;
        }
    });

    if (updated)
    {
        syncProgramToSimulator();
        refreshInstructionLists();
        notifyProgramChanged();
    }
}

namespace
{
bool stripWaypointIds(QVector<RobotProgramNode>& nodes, const QSet<QString>& ids)
{
    bool changed = false;
    for (int index = nodes.size() - 1; index >= 0; --index)
    {
        RobotProgramNode& node = nodes[index];
        if (node.isGroup())
        {
            if (stripWaypointIds(node.children, ids))
            {
                changed = true;
            }
            if (node.children.isEmpty())
            {
                nodes.removeAt(index);
                changed = true;
            }
            continue;
        }
        if (ids.contains(node.instruction.sceneObjectId) || ids.contains(node.instruction.viaSceneObjectId))
        {
            nodes.removeAt(index);
            changed = true;
        }
    }
    return changed;
}
} // namespace

void RobotArmParamsPanel::removePolishingTrajectory(const RobotPoseWaypointBatch& batch)
{
    if (!arm_)
    {
        return;
    }
    QSet<QString> ids;
    for (const RobotPoseWaypointData& waypoint : batch.all())
    {
        if (!waypoint.id.isEmpty())
        {
            ids.insert(waypoint.id);
        }
    }
    if (ids.isEmpty())
    {
        return;
    }
    if (!stripWaypointIds(currentProgram().roots(), ids))
    {
        return;
    }
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

void RobotArmParamsPanel::restorePolishingTrajectory(const RobotPoseWaypointBatch& batch)
{
    if (!arm_ || batch.all().empty())
    {
        return;
    }

    auto appendGroup = [&](RobotProgramNode& parent, const QString& name, const std::vector<RobotPoseWaypointData>& waypoints) {
        if (waypoints.empty())
        {
            return;
        }
        RobotProgramNode group = RobotProgramNode::makeGroup(name);
        for (const RobotPoseWaypointData& waypoint : waypoints)
        {
            RobotMotionInstruction instruction = makeLinearInstruction(waypoint.poseMm);
            instruction.name = waypoint.name;
            instruction.sceneObjectId = waypoint.id;
            group.children.append(RobotProgramNode::makeInstruction(instruction));
        }
        parent.children.append(group);
    };

    RobotProgramNode rootGroup = RobotProgramNode::makeGroup(tr("打磨轨迹"));
    appendGroup(rootGroup, tr("进刀指令组"), batch.approach);
    appendGroup(rootGroup, tr("加工指令组"), batch.machining);
    appendGroup(rootGroup, tr("退刀指令组"), batch.retract);
    if (rootGroup.children.isEmpty())
    {
        return;
    }
    currentProgram().addRootNode(rootGroup);
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

void RobotArmParamsPanel::removePoseWaypointBySceneId(const QString& id)
{
    if (!arm_ || id.isEmpty())
    {
        return;
    }

    bool changed = false;
    currentProgram().forEachInstructionNode([&](RobotMotionInstruction& instruction, const QVector<int>&) {
        if (instruction.sceneObjectId == id)
        {
            instruction.sceneObjectId.clear();
            changed = true;
        }
        if (instruction.viaSceneObjectId == id)
        {
            instruction.viaSceneObjectId.clear();
            changed = true;
        }
    });

    if (changed)
    {
        syncProgramToSimulator();
        refreshInstructionLists();
        notifyProgramChanged();
    }
}

void RobotArmParamsPanel::clearArm()
{
    onClearInstructions();
    arm_.reset();
    programSimulator_->bindArm(nullptr);
    clearJointControlsLayout();
    updateArmContentVisibility();
}

void RobotArmParamsPanel::clearJointControlsLayout()
{
    jointSliders_.clear();
    jointValueLabels_.clear();
    if (!jointsLayout_)
    {
        return;
    }

    while (QLayoutItem* item = jointsLayout_->takeAt(0))
    {
        if (QWidget* widget = item->widget())
        {
            delete widget;
        }
        delete item;
    }
}

void RobotArmParamsPanel::refreshFromArm()
{
    if (!arm_)
    {
        return;
    }

    const auto& values = arm_->jointValues();
    for (size_t index = 0; index < jointSliders_.size() && index < values.size(); ++index)
    {
        QSignalBlocker blocker(jointSliders_[index]);
        jointSliders_[index]->setValue(jointRadiansToSlider(values[index], static_cast<int>(index)));
        if (index < jointValueLabels_.size())
        {
            const QString jointName = arm_->jointNameAt(index);
            if (arm_->jointIsPrismaticAt(index))
            {
                jointValueLabels_[index]->setText(
                    QStringLiteral("%1: %2 m").arg(jointName).arg(values[index], 0, 'f', 4));
            }
            else
            {
                jointValueLabels_[index]->setText(
                    QStringLiteral("%1: %2°")
                        .arg(jointName)
                        .arg(MathUtils::radToDeg(values[index]), 0, 'f', 2));
            }
        }
    }
}

void RobotArmParamsPanel::rebuildJointControls()
{
    clearJointControlsLayout();

    if (!arm_)
    {
        return;
    }

    const size_t jointCount = arm_->actuatedJointCount();
    for (size_t index = 0; index < jointCount; ++index)
    {
        auto* rowWidget = new QWidget;
        auto* row = new QHBoxLayout(rowWidget);
        row->setContentsMargins(0, 0, 0, 0);
        auto* label = new QLabel(arm_->jointNameAt(index), rowWidget);
        auto* slider = new QSlider(Qt::Horizontal, rowWidget);
        slider->setMinimum(jointRadiansToSlider(arm_->jointMinLimitAt(index), static_cast<int>(index)));
        slider->setMaximum(jointRadiansToSlider(arm_->jointMaxLimitAt(index), static_cast<int>(index)));
        slider->setValue(jointRadiansToSlider(arm_->jointValues()[index], static_cast<int>(index)));
        auto* valueLabel = new QLabel(rowWidget);
        row->addWidget(label);
        row->addWidget(slider, 1);
        row->addWidget(valueLabel);
        jointsLayout_->addWidget(rowWidget);

        connect(slider, &QSlider::valueChanged, this, &RobotArmParamsPanel::onJointSliderChanged);
        jointSliders_.push_back(slider);
        jointValueLabels_.push_back(valueLabel);
    }
    jointsLayout_->addStretch();
}

double RobotArmParamsPanel::sliderToJointRadians(int sliderValue, int jointIndex) const
{
    Q_UNUSED(jointIndex);
    return sliderValue / static_cast<double>(kSliderScale);
}

int RobotArmParamsPanel::jointRadiansToSlider(double radians, int jointIndex) const
{
    Q_UNUSED(jointIndex);
    return static_cast<int>(std::lround(radians * kSliderScale));
}

void RobotArmParamsPanel::onJointSliderChanged(int value)
{
    if (!arm_)
    {
        return;
    }

    auto* slider = qobject_cast<QSlider*>(sender());
    if (!slider)
    {
        return;
    }

    const int jointIndex = static_cast<int>(std::distance(
        jointSliders_.begin(),
        std::find(jointSliders_.begin(), jointSliders_.end(), slider)));
    if (jointIndex < 0 || static_cast<size_t>(jointIndex) >= arm_->actuatedJointCount())
    {
        return;
    }

    const double radians = sliderToJointRadians(value, jointIndex);
    arm_->setJointValue(jointIndex, radians);
    if (static_cast<size_t>(jointIndex) < jointValueLabels_.size())
    {
        const QString jointName = arm_->jointNameAt(static_cast<size_t>(jointIndex));
        if (arm_->jointIsPrismaticAt(static_cast<size_t>(jointIndex)))
        {
            jointValueLabels_[static_cast<size_t>(jointIndex)]->setText(
                QStringLiteral("%1: %2 m").arg(jointName).arg(radians, 0, 'f', 4));
        }
        else
        {
            jointValueLabels_[static_cast<size_t>(jointIndex)]->setText(
                QStringLiteral("%1: %2°")
                    .arg(jointName)
                    .arg(MathUtils::radToDeg(radians), 0, 'f', 2));
        }
    }
    emit armChanged();
}

void RobotArmParamsPanel::applyTheme()
{
    const RobotAppTheme::ThemeColors colors = RobotAppTheme::colorsFor(RobotAppTheme::currentTheme());
    if (instructionPaletteFrame_)
    {
        instructionPaletteFrame_->setStyleSheet(
            QStringLiteral(
                "QFrame#instructionPaletteFrame {"
                "  background: %1;"
                "  border: 1px solid %2;"
                "  border-radius: 6px;"
                "}")
                .arg(colors.inputBackground, colors.border));
    }
    if (programTree_)
    {
        programTree_->setStyleSheet(
            QStringLiteral(
                "QTreeWidget {"
                "  background: %1;"
                "  color: %2;"
                "  border: 1px solid %3;"
                "}"
                "QTreeWidget::item:selected {"
                "  background: %4;"
                "  color: %2;"
                "}")
                .arg(colors.inputBackground, colors.primaryText, colors.border, colors.selectionBackground));
    }
    rebuildInstructionPalette();
}

void RobotArmParamsPanel::onInstructionCategoryChanged(int)
{
    rebuildInstructionPalette();
}

void RobotArmParamsPanel::rebuildInstructionPalette()
{
    if (!instructionPaletteLayout_ || !instructionCategoryCombo_)
    {
        return;
    }

    while (QLayoutItem* item = instructionPaletteLayout_->takeAt(0))
    {
        if (QWidget* widget = item->widget())
        {
            widget->deleteLater();
        }
        delete item;
    }

    const auto category = static_cast<RobotInstructionCategory>(
        instructionCategoryCombo_->currentData().toInt());

    std::vector<RobotMotionInstructionType> types;
    if (category == RobotInstructionCategory::Logic)
    {
        types = {
            RobotMotionInstructionType::Wait,
            RobotMotionInstructionType::On,
            RobotMotionInstructionType::Off,
            RobotMotionInstructionType::Set,
            RobotMotionInstructionType::SetUserFrame,
            RobotMotionInstructionType::SetToolFrame};
    }
    else if (category == RobotInstructionCategory::General)
    {
        types = {RobotMotionInstructionType::Group, RobotMotionInstructionType::Call};
    }
    else
    {
        types = {
            RobotMotionInstructionType::P2P,
            RobotMotionInstructionType::Linear,
            RobotMotionInstructionType::Circular};
    }

    for (int index = 0; index < static_cast<int>(types.size()); ++index)
    {
        const RobotMotionInstructionType type = types[index];
        auto* button = new QToolButton(instructionPaletteFrame_);
        button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
        button->setIcon(QIcon(makeInstructionIcon(type)));
        button->setIconSize(QSize(kInstructionIconSize, kInstructionIconSize));
        button->setText(robotMotionInstructionTypeLabel(type));
        button->setFixedSize(kInstructionButtonWidth, kInstructionButtonHeight);
        button->setAutoRaise(true);
        button->setProperty("instructionType", static_cast<int>(type));
        button->setToolTip(tr("添加 %1 指令").arg(robotMotionInstructionTypeLabel(type)));
        connect(button, &QToolButton::clicked, this, &RobotArmParamsPanel::onInstructionToolClicked);
        instructionPaletteLayout_->addWidget(
            button,
            index / kInstructionPaletteColumns,
            index % kInstructionPaletteColumns);
    }
}

void RobotArmParamsPanel::onInstructionToolClicked()
{
    auto* button = qobject_cast<QToolButton*>(sender());
    if (!button)
    {
        return;
    }
    const auto type = static_cast<RobotMotionInstructionType>(
        button->property("instructionType").toInt());
    addInstructionOfType(type);
}

void RobotArmParamsPanel::attachInstructionPoseWaypoints(RobotMotionInstruction& instruction)
{
    if (!arm_ || !robotInstructionIsMotion(instruction.type))
    {
        return;
    }

    // 运动指令显示终点三轴；Circular 另加中间点。起点不入库、不建场景点位。
    instruction.sceneObjectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
    emit poseWaypointAdded(
        instruction.sceneObjectId,
        instruction.name,
        waypointDisplayPose(instruction, instruction.target),
        arm_->id());

    if (instruction.type == RobotMotionInstructionType::Circular)
    {
        instruction.viaSceneObjectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        emit poseWaypointAdded(
            instruction.viaSceneObjectId,
            instruction.name + QStringLiteral("_via"),
            waypointDisplayPose(instruction, instruction.via),
            arm_->id());
    }
}

int RobotArmParamsPanel::appendLinearPoses(const std::vector<Pose6d>& posesMm)
{
    if (!arm_ || posesMm.empty())
    {
        return 0;
    }

    const int startCount = currentProgram().instructionCount();
    const RobotArmFrameEntry* userFrame = frameSet_.findEntry(frameSet_.activeUserFrameId());
    for (const Pose6d& pose : posesMm)
    {
        const Pose6d tcpInUserFrame = userFrame
            ? RobotArmFrameKinematics::tcpInBaseToTcpInUserFrame(pose, *userFrame)
            : pose;
        RobotMotionInstruction instruction = makeLinearInstruction(tcpInUserFrame);
        attachInstructionPoseWaypoints(instruction);
        currentProgram().addInstruction(instruction);
    }

    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();

    const int newIndex = currentProgram().instructionCount() - 1;
    if (QTreeWidgetItem* item = findItemByFlatIndex(newIndex))
    {
        programTree_->setCurrentItem(item);
    }
    activateInstructionProperties(newIndex);
    return currentProgram().instructionCount() - startCount;
}

RobotMotionInstruction RobotArmParamsPanel::makeLinearInstruction(const Pose6d& poseMm) const
{
    RobotMotionInstruction instruction;
    instruction.type = RobotMotionInstructionType::Linear;
    instruction.name = QStringLiteral("%1_%2")
        .arg(robotMotionInstructionTypeLabel(RobotMotionInstructionType::Linear))
        .arg(currentProgram().instructionCount() + 1);
    instruction.target = poseMm;
    stampMotionInstructionFrameContext(instruction);
    return instruction;
}

int RobotArmParamsPanel::appendPolishingTrajectory(
    const std::vector<Pose6d>& approachMm,
    const std::vector<Pose6d>& machiningMm,
    const std::vector<Pose6d>& retractMm)
{
    if (!arm_)
    {
        return 0;
    }

    const int startCount = currentProgram().instructionCount();
    int sequence = startCount;
    auto appendLinesToGroup = [&](RobotProgramNode& group,
                                  const std::vector<Pose6d>& poses,
                                  std::vector<RobotPoseWaypointData>& recorded) {
        recorded.reserve(poses.size());
        for (const Pose6d& pose : poses)
        {
            RobotMotionInstruction instruction = makeLinearInstruction(pose);
            ++sequence;
            instruction.name = QStringLiteral("%1_%2")
                                   .arg(robotMotionInstructionTypeLabel(RobotMotionInstructionType::Linear))
                                   .arg(sequence);
            instruction.sceneObjectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
            RobotPoseWaypointData data;
            data.id = instruction.sceneObjectId;
            data.name = instruction.name;
            data.poseMm = waypointDisplayPose(instruction, instruction.target);
            data.armId = arm_->id();
            recorded.push_back(data);
            group.children.append(RobotProgramNode::makeInstruction(instruction));
        }
    };
    RobotPoseWaypointBatch batch;

    RobotProgramNode rootGroup = RobotProgramNode::makeGroup(tr("打磨轨迹"));
    RobotProgramNode approachGroup = RobotProgramNode::makeGroup(tr("进刀指令组"));
    RobotProgramNode machiningGroup = RobotProgramNode::makeGroup(tr("加工指令组"));
    RobotProgramNode retractGroup = RobotProgramNode::makeGroup(tr("退刀指令组"));
    appendLinesToGroup(approachGroup, approachMm, batch.approach);
    appendLinesToGroup(machiningGroup, machiningMm, batch.machining);
    appendLinesToGroup(retractGroup, retractMm, batch.retract);
    if (!approachGroup.children.isEmpty())
    {
        rootGroup.children.append(approachGroup);
    }
    if (!machiningGroup.children.isEmpty())
    {
        rootGroup.children.append(machiningGroup);
    }
    if (!retractGroup.children.isEmpty())
    {
        rootGroup.children.append(retractGroup);
    }
    if (!rootGroup.children.isEmpty())
    {
        currentProgram().addRootNode(rootGroup);
    }

    if (currentProgram().instructionCount() == startCount)
    {
        return 0;
    }

    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();

    const int newIndex = currentProgram().instructionCount() - 1;
    if (QTreeWidgetItem* item = findItemByFlatIndex(newIndex))
    {
        programTree_->setCurrentItem(item);
    }
    activateInstructionProperties(newIndex);
    Q_EMIT poseWaypointBatchAdded(batch);
    return currentProgram().instructionCount() - startCount;
}

void RobotArmParamsPanel::addInstructionOfType(RobotMotionInstructionType type)
{
    if (!arm_)
    {
        return;
    }

    if (type == RobotMotionInstructionType::Group)
    {
        currentProgram().addGroup(tr("分组_%1").arg(currentProgram().roots().size() + 1));
        syncProgramToSimulator();
        refreshInstructionLists();
        notifyProgramChanged();
        if (programTree_ && programTree_->topLevelItemCount() > 0)
        {
            programTree_->setCurrentItem(programTree_->topLevelItem(programTree_->topLevelItemCount() - 1));
        }
        return;
    }

    RobotMotionInstruction instruction;
    instruction.type = type;
    instruction.name = QStringLiteral("%1_%2")
        .arg(robotMotionInstructionTypeLabel(type))
        .arg(currentProgram().instructionCount() + 1);

    if (robotInstructionIsMotion(type))
    {
        instruction.target = currentTcpTargetInUserFrame();
        stampMotionInstructionFrameContext(instruction);
        if (type == RobotMotionInstructionType::Circular)
        {
            // Circular 只存：via（中间点）+ target（终点）。
            // 仿真起点取上一条运动终点，无则当前末端。
            Pose6d startPose = instruction.target;
            for (int index = currentProgram().instructionCount() - 1; index >= 0; --index)
            {
                const RobotMotionInstruction& previous = currentProgram().instructions()[index];
                if (robotInstructionIsMotion(previous.type))
                {
                    startPose = previous.target;
                    break;
                }
            }
            // 起点与终点过近时沿 X 拉开一小段，via 再侧向偏一点，形成浅弧。
            const double dx = instruction.target.x - startPose.x;
            const double dy = instruction.target.y - startPose.y;
            const double dz = instruction.target.z - startPose.z;
            if ((dx * dx + dy * dy + dz * dz) < kArcMinChordMm * kArcMinChordMm)
            {
                instruction.target.x += kArcDefaultChordMm;
            }
            instruction.via.x = 0.5 * (startPose.x + instruction.target.x);
            instruction.via.y = 0.5 * (startPose.y + instruction.target.y);
            instruction.via.z = 0.5 * (startPose.z + instruction.target.z);
            instruction.via.rx = 0.5 * (startPose.rx + instruction.target.rx);
            instruction.via.ry = 0.5 * (startPose.ry + instruction.target.ry);
            instruction.via.rz = 0.5 * (startPose.rz + instruction.target.rz);
            instruction.via.y += kArcViaOffsetMm;
        }
        attachInstructionPoseWaypoints(instruction);
    }
    else if (type == RobotMotionInstructionType::Call)
    {
        instruction.sceneObjectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        instruction.durationMs = 0;
        for (const RobotArmProgramEntry& entry : programSet_.programs())
        {
            if (entry.id != programSet_.activeProgramId())
            {
                instruction.calledProgramId = entry.id;
                break;
            }
        }
    }
    else if (robotInstructionIsLogic(type))
    {
        instruction.sceneObjectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        switch (type)
        {
        case RobotMotionInstructionType::Wait:
            instruction.durationMs = 2000;
            instruction.waitMode = RobotWaitMode::Time;
            break;
        case RobotMotionInstructionType::On:
            instruction.durationMs = 200;
            instruction.actionSignal = QStringLiteral("DO1");
            break;
        case RobotMotionInstructionType::Off:
            instruction.durationMs = 200;
            instruction.actionSignal = QStringLiteral("DO1");
            break;
        case RobotMotionInstructionType::Set:
            instruction.durationMs = 200;
            instruction.actionSignal = QStringLiteral("SIG-1");
            instruction.actionValue = 0;
            break;
        case RobotMotionInstructionType::SetUserFrame:
            instruction.durationMs = 200;
            instruction.frameEntryId = frameSet_.activeUserFrameId();
            break;
        case RobotMotionInstructionType::SetToolFrame:
            instruction.durationMs = 200;
            instruction.frameEntryId = frameSet_.activeToolFrameId();
            break;
        default:
            break;
        }
    }

    currentProgram().addInstruction(instruction);
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();

    const int newIndex = currentProgram().instructionCount() - 1;
    if (QTreeWidgetItem* item = findItemByFlatIndex(newIndex))
    {
        programTree_->setCurrentItem(item);
    }
    activateInstructionProperties(newIndex);
}

void RobotArmParamsPanel::removeWaypointForInstruction(const RobotMotionInstruction& instruction)
{
    if (!instruction.sceneObjectId.isEmpty())
    {
        emit poseWaypointRemoved(instruction.sceneObjectId);
    }
    if (!instruction.viaSceneObjectId.isEmpty())
    {
        emit poseWaypointRemoved(instruction.viaSceneObjectId);
    }
}

void RobotArmParamsPanel::removeNodeAtPath(const QVector<int>& path)
{
    const RobotProgramNode* node = currentProgram().nodeAt(path);
    if (!node)
    {
        return;
    }

    removeWaypointsForNode(*node);
    const int flatIndex = currentProgram().pathToFlatIndex(path);
    if (selectedInstructionIndex_ == flatIndex)
    {
        selectedInstructionIndex_ = -1;
        selectedNodePath_.clear();
    }
    else if (flatIndex >= 0 && selectedInstructionIndex_ > flatIndex)
    {
        --selectedInstructionIndex_;
    }

    currentProgram().removeAtPath(path);
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

void RobotArmParamsPanel::removeInstructionAt(int index)
{
    removeNodeAtPath(currentProgram().flatIndexToPath(index));
}

void RobotArmParamsPanel::onProgramListContextMenu(const QPoint& position)
{
    if (!programTree_)
    {
        return;
    }

    QTreeWidgetItem* item = programTree_->itemAt(position);
    const bool isGroupItem = item && item->data(0, kRoleIsGroup).toBool();
    QMenu menu(this);
    if (isGroupItem)
    {
        QAction* renameAction = menu.addAction(tr("重命名分组"));
        connect(renameAction, &QAction::triggered, this, &RobotArmParamsPanel::onRenameGroupRequested);
        menu.addSeparator();
    }
    QAction* deleteAction = menu.addAction(isGroupItem ? tr("删除分组") : tr("删除指令"));
    deleteAction->setEnabled(item != nullptr);
    QAction* clearAction = menu.addAction(tr("清空程序"));
    clearAction->setEnabled(!currentProgram().roots().isEmpty());

    renameGroupPath_ = isGroupItem ? nodePathFromItem(item) : QVector<int>{};
    QAction* chosen = menu.exec(programTree_->viewport()->mapToGlobal(position));
    if (chosen == deleteAction && item != nullptr)
    {
        const QVector<int> path = nodePathFromItem(item);
        if (!path.isEmpty())
        {
            removeNodeAtPath(path);
        }
        else
        {
            removeInstructionAt(instructionIndexFromItem(item));
        }
    }
    else if (chosen == clearAction)
    {
        onClearInstructions();
    }
}

void RobotArmParamsPanel::onRemoveSelectedInstruction()
{
    if (!programTree_)
    {
        return;
    }
    removeInstructionAt(instructionIndexFromItem(programTree_->currentItem()));
}

void RobotArmParamsPanel::onProgramTreeItemClicked(QTreeWidgetItem* item, int column)
{
    Q_UNUSED(column);
    if (!item)
    {
        return;
    }

    const int instructionIndex = instructionIndexFromItem(item);
    activateInstructionProperties(instructionIndex);

    const QString sceneObjectId = item->data(0, kRoleSceneObjectId).toString();
    if (!sceneObjectId.isEmpty() &&
        instructionIndex >= 0 &&
        instructionIndex < currentProgram().instructionCount() &&
        robotInstructionIsMotion(currentProgram().instructions()[instructionIndex].type))
    {
        emit poseWaypointActivateRequested(sceneObjectId);
    }

    if (!arm_ || (programSimulator_ && programSimulator_->isPlaying()))
    {
        return;
    }

    const QString pointRole = item->data(0, kRolePointRole).toString();
    if (pointRole == QLatin1String(kPointRoleLogic) || pointRole == QLatin1String(kPointRoleCall))
    {
        return;
    }

    if (instructionIndex < 0 || instructionIndex >= currentProgram().instructionCount())
    {
        return;
    }

    const RobotMotionInstruction& sourceInstruction = currentProgram().instructions()[instructionIndex];
    if (!robotInstructionIsMotion(sourceInstruction.type))
    {
        return;
    }

    RobotMotionInstruction instruction = sourceInstruction;
    backfillMotionInstructionFramesForPlay(instruction);

    const RobotProgramFrameContext frameContext = RobotProgramFrameContext::fromProgramPrefix(
        currentProgram(),
        instructionIndex,
        frameSet_);
    const Pose6d& targetPose =
        (pointRole == QLatin1String(kPointRoleVia)) ? instruction.via : instruction.target;
    const Pose6d flangeGoal = RobotArmFrameKinematics::motionInstructionToFlangeInBase(
        instruction,
        targetPose,
        frameSet_,
        frameContext);
    QString ikError;
    if (!arm_->computeInverseKinematics(RobotTransform3d::fromPose(flangeGoal), &ikError))
    {
        if (programStatusLabel_)
        {
            programStatusLabel_->setText(
                ikError.isEmpty() ? tr("逆解失败，无法到达该点位") : ikError);
        }
        return;
    }

    refreshFromArm();
    emit armChanged();
    if (programStatusLabel_)
    {
        programStatusLabel_->setText(tr("已移动到点位: %1").arg(item->text(0)));
    }
}

void RobotArmParamsPanel::clearInstructionSelection()
{
    const bool treeHasSelection = programTree_ && programTree_->currentItem();
    if (selectedInstructionIndex_ < 0 && !treeHasSelection)
    {
        return;
    }

    if (!programTree_)
    {
        selectedInstructionIndex_ = -1;
        selectedNodePath_.clear();
        emit instructionSelectionCleared();
        return;
    }

    const QSignalBlocker blocker(programTree_);
    programTree_->clearSelection();
    programTree_->setCurrentItem(nullptr);
    selectedNodePath_.clear();
    activateInstructionProperties(-1);
}

void RobotArmParamsPanel::onClearInstructions()
{
    removeWaypointsForProgram(currentProgram());
    currentProgram().clear();
    selectedInstructionIndex_ = -1;
    selectedNodePath_.clear();
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

void RobotArmParamsPanel::activateInstructionProperties(int instructionIndex)
{
    if (instructionIndex < 0 || instructionIndex >= currentProgram().instructionCount())
    {
        selectedInstructionIndex_ = -1;
        selectedNodePath_.clear();
        emit instructionSelectionCleared();
        return;
    }

    selectedInstructionIndex_ = instructionIndex;
    const RobotMotionInstruction& instruction = currentProgram().instructions()[instructionIndex];
    if (instruction.type == RobotMotionInstructionType::Call)
    {
        QStringList programIds;
        QStringList programNames;
        buildCallableProgramLists(&programIds, &programNames);
        emit callInstructionActivateRequested(instructionIndex, instruction, programIds, programNames);
    }
    else if (instruction.type == RobotMotionInstructionType::Wait ||
             instruction.type == RobotMotionInstructionType::On ||
             instruction.type == RobotMotionInstructionType::Off ||
             instruction.type == RobotMotionInstructionType::Set)
    {
        emit logicInstructionActivateRequested(instructionIndex, instruction);
    }
    else if (instruction.type == RobotMotionInstructionType::SetUserFrame ||
             instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        emit frameInstructionActivateRequested(instructionIndex, instruction, frameSet_);
    }
}

void RobotArmParamsPanel::buildCallableProgramLists(
    QStringList* programIds,
    QStringList* programNames) const
{
    if (!programIds || !programNames)
    {
        return;
    }

    programIds->clear();
    programNames->clear();
    const QString activeId = programSet_.activeProgramId();
    for (const RobotArmProgramEntry& entry : programSet_.programs())
    {
        if (entry.id == activeId)
        {
            continue;
        }
        programIds->append(entry.id);
        programNames->append(entry.name);
    }
}

void RobotArmParamsPanel::applyLogicInstructionEdit(
    int index,
    const RobotMotionInstruction& edited)
{
    if (!currentProgram().mutateInstructionAtFlatIndex(index, [&](RobotMotionInstruction& instruction) {
            if (instruction.type != RobotMotionInstructionType::Wait &&
                instruction.type != RobotMotionInstructionType::On &&
                instruction.type != RobotMotionInstructionType::Off &&
                instruction.type != RobotMotionInstructionType::Set)
            {
                return;
            }
            if (instruction.type != edited.type)
            {
                return;
            }
            instruction.name = edited.name;
            instruction.waitMode = edited.waitMode;
            instruction.actionValue = edited.actionValue;
            instruction.actionSignal = edited.actionSignal;
            if (instruction.type == RobotMotionInstructionType::Wait &&
                instruction.waitMode != RobotWaitMode::Time)
            {
                instruction.durationMs = std::max(0, edited.durationMs);
            }
            else
            {
                instruction.durationMs = std::max(100, edited.durationMs);
            }
        }))
    {
        return;
    }

    selectedInstructionIndex_ = index;
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
    if (programStatusLabel_)
    {
        programStatusLabel_->setText(
            tr("已更新 %1 属性").arg(robotMotionInstructionTypeLabel(edited.type)));
    }
}

void RobotArmParamsPanel::applyCallInstructionEdit(
    int index,
    const RobotMotionInstruction& edited)
{
    if (!currentProgram().mutateInstructionAtFlatIndex(index, [&](RobotMotionInstruction& instruction) {
            if (instruction.type != RobotMotionInstructionType::Call ||
                edited.type != RobotMotionInstructionType::Call)
            {
                return;
            }
            instruction.name = edited.name;
            instruction.calledProgramId = edited.calledProgramId;
            instruction.durationMs = 0;
        }))
    {
        return;
    }

    selectedInstructionIndex_ = index;
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
    const RobotMotionInstruction& instruction = currentProgram().instructions()[index];
    if (programStatusLabel_)
    {
        const RobotArmProgramEntry* target = programSet_.findEntry(instruction.calledProgramId);
        programStatusLabel_->setText(
            tr("已更新 CALL → %1").arg(target ? target->name : instruction.calledProgramId));
    }
}

void RobotArmParamsPanel::notifyProgramChanged()
{
    emit programChanged(programSet_);
}

Pose6d RobotArmParamsPanel::currentFlangePose() const
{
    if (!arm_)
    {
        return Pose6d{};
    }
    return arm_->endEffectorPose();
}

Pose6d RobotArmParamsPanel::currentTcpPoseInBase() const
{
    if (!arm_)
    {
        return Pose6d{};
    }
    return RobotArmFrameKinematics::activeToolTcpInBase(arm_->endEffectorPose(), frameSet_);
}

Pose6d RobotArmParamsPanel::currentTcpTargetInUserFrame() const
{
    const RobotArmFrameEntry* userFrame = frameSet_.findEntry(frameSet_.activeUserFrameId());
    const RobotArmFrameEntry* toolFrame = frameSet_.findEntry(frameSet_.activeToolFrameId());
    if (!arm_ || !userFrame || !toolFrame)
    {
        return currentTcpPoseInBase();
    }
    return RobotArmFrameKinematics::flangeInBaseToTcpInUserFrame(
        currentFlangePose(),
        *userFrame,
        *toolFrame);
}

Pose6d RobotArmParamsPanel::waypointDisplayPose(
    const RobotMotionInstruction& instruction,
    const Pose6d& storedPose) const
{
    RobotProgramFrameContext context = RobotProgramFrameContext::fromFrameSet(frameSet_);
    return RobotArmFrameKinematics::motionTargetToTcpInBase(
        storedPose,
        instruction.targetInUserFrame,
        frameSet_,
        context,
        instruction.userFrameEntryId);
}

void RobotArmParamsPanel::stampMotionInstructionFrameContext(RobotMotionInstruction& instruction) const
{
    if (!robotInstructionIsMotion(instruction.type))
    {
        return;
    }
    instruction.userFrameEntryId = frameSet_.activeUserFrameId();
    instruction.toolFrameEntryId = frameSet_.activeToolFrameId();
    instruction.targetInUserFrame = true;
}

Pose6d RobotArmParamsPanel::waypointStoredPoseFromDisplay(const Pose6d& displayPose) const
{
    const RobotArmFrameEntry* userFrame = frameSet_.findEntry(frameSet_.activeUserFrameId());
    if (!userFrame)
    {
        return displayPose;
    }
    return RobotArmFrameKinematics::tcpInBaseToTcpInUserFrame(displayPose, *userFrame);
}

QString RobotArmParamsPanel::formatInstructionSummary(
    const RobotMotionInstruction& instruction,
    int displayNumber) const
{
    const QString typeLabel = robotMotionInstructionTypeLabel(instruction.type);
    if (instruction.type == RobotMotionInstructionType::SetUserFrame ||
        instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        const RobotArmFrameEntry* entry = frameSet_.findEntry(instruction.frameEntryId);
        const QString frameName = entry ? entry->name : QStringLiteral("(未指定)");
        const QString prefix = instruction.type == RobotMotionInstructionType::SetUserFrame
            ? QStringLiteral("SetUF")
            : QStringLiteral("SetTool");
        return QStringLiteral("%1. [%2] %3").arg(displayNumber).arg(prefix).arg(frameName);
    }

    if (robotInstructionIsLogic(instruction.type))
    {
        QString detail;
        switch (instruction.type)
        {
        case RobotMotionInstructionType::Wait:
            if (instruction.waitMode == RobotWaitMode::IoSignal)
            {
                detail = instruction.actionSignal.isEmpty()
                    ? QStringLiteral("IO (未指定)")
                    : QStringLiteral("%1=%2").arg(
                          instruction.actionSignal,
                          instruction.actionValue != 0 ? QStringLiteral("1") : QStringLiteral("0"));
            }
            else if (instruction.waitMode == RobotWaitMode::RegisterEqual)
            {
                detail = instruction.actionSignal.isEmpty()
                    ? QStringLiteral("寄存器 (未指定)")
                    : QStringLiteral("%1 == %2").arg(instruction.actionSignal).arg(instruction.actionValue);
            }
            else
            {
                detail = QStringLiteral("%1 s")
                    .arg(instruction.durationMs / 1000.0, 0, 'f', 2);
            }
            break;
        case RobotMotionInstructionType::On:
        case RobotMotionInstructionType::Off:
            detail = instruction.actionSignal.isEmpty()
                ? QStringLiteral("(未指定信号)")
                : instruction.actionSignal;
            break;
        case RobotMotionInstructionType::Set:
            detail = instruction.actionSignal.isEmpty()
                ? QStringLiteral("(未指定信号)")
                : QStringLiteral("%1 = %2").arg(instruction.actionSignal).arg(instruction.actionValue);
            break;
        default:
            detail = instructionDescription(instruction.type);
            break;
        }
        return QStringLiteral("%1. [%2] %3")
            .arg(displayNumber)
            .arg(typeLabel)
            .arg(detail);
    }

    if (instruction.type == RobotMotionInstructionType::Call)
    {
        const RobotArmProgramEntry* target = programSet_.findEntry(instruction.calledProgramId);
        const QString programName = target
            ? target->name
            : (instruction.calledProgramId.isEmpty()
                ? QStringLiteral("(未指定程序)")
                : instruction.calledProgramId);
        return QStringLiteral("%1. [CALL] %2").arg(displayNumber).arg(programName);
    }

    const auto formatMm = [](double mm) {
        return QString::number(mm, 'f', 1);
    };
    const auto formatDeg = [](double degrees) {
        return QString::number(degrees, 'f', 1);
    };
    const auto formatPoseSummary = [&](const Pose6d& pose) {
        return QStringLiteral("X=%1 Y=%2 Z=%3 Rx=%4 Ry=%5 Rz=%6")
            .arg(formatMm(pose.x))
            .arg(formatMm(pose.y))
            .arg(formatMm(pose.z))
            .arg(formatDeg(pose.rx))
            .arg(formatDeg(pose.ry))
            .arg(formatDeg(pose.rz));
    };

    QString frameSuffix;
    if (instruction.targetInUserFrame)
    {
        const RobotArmFrameEntry* userFrame = frameSet_.findEntry(instruction.userFrameEntryId);
        const RobotArmFrameEntry* toolFrame =
            RobotArmFrameKinematics::resolveMotionToolFrameEntry(
                frameSet_,
                RobotProgramFrameContext::fromFrameSet(frameSet_),
                instruction.toolFrameEntryId);
        const QString ufName = userFrame ? userFrame->name : QStringLiteral("UF");
        const QString utName = toolFrame ? toolFrame->name : QStringLiteral("UT");
        frameSuffix = QStringLiteral(" [%1/%2]").arg(ufName, utName);
    }

    if (instruction.type == RobotMotionInstructionType::Circular)
    {
        return QStringLiteral("%1. [%2] 终点 %3 mm%4")
            .arg(displayNumber)
            .arg(typeLabel)
            .arg(formatPoseSummary(instruction.target))
            .arg(frameSuffix);
    }

    return QStringLiteral("%1. [%2] 终点 %3 mm%4")
        .arg(displayNumber)
        .arg(typeLabel)
        .arg(formatPoseSummary(instruction.target))
        .arg(frameSuffix);
}

QString RobotArmParamsPanel::formatGroupSummary(const QString& groupName, int displayNumber) const
{
    const QString label = groupName.isEmpty() ? tr("(未命名分组)") : groupName;
    return QStringLiteral("%1. [%2] %3")
        .arg(displayNumber)
        .arg(robotMotionInstructionTypeLabel(RobotMotionInstructionType::Group))
        .arg(label);
}

QString RobotArmParamsPanel::formatViaSummary(const RobotMotionInstruction& instruction) const
{
    const auto formatMm = [](double mm) {
        return QString::number(mm, 'f', 1);
    };
    const auto formatDeg = [](double degrees) {
        return QString::number(degrees, 'f', 1);
    };
    return QStringLiteral("Circular 中间点 X=%1 Y=%2 Z=%3 Rx=%4 Ry=%5 Rz=%6 mm")
        .arg(formatMm(instruction.via.x))
        .arg(formatMm(instruction.via.y))
        .arg(formatMm(instruction.via.z))
        .arg(formatDeg(instruction.via.rx))
        .arg(formatDeg(instruction.via.ry))
        .arg(formatDeg(instruction.via.rz));
}

int RobotArmParamsPanel::instructionIndexFromItem(const QTreeWidgetItem* item) const
{
    if (!item)
    {
        return -1;
    }
    bool ok = false;
    const int index = item->data(0, kRoleInstructionIndex).toInt(&ok);
    return ok ? index : -1;
}

QVector<int> RobotArmParamsPanel::nodePathFromItem(const QTreeWidgetItem* item) const
{
    if (!item)
    {
        return {};
    }
    return RobotRobotProgram::pathFromString(item->data(0, kRoleNodePath).toString());
}

QTreeWidgetItem* RobotArmParamsPanel::findItemBySceneObjectIdRecursive(
    QTreeWidgetItem* item,
    const QString& id) const
{
    if (!item || id.isEmpty())
    {
        return nullptr;
    }
    if (item->data(0, kRoleSceneObjectId).toString() == id)
    {
        return item;
    }
    for (int childIndex = 0; childIndex < item->childCount(); ++childIndex)
    {
        if (QTreeWidgetItem* found = findItemBySceneObjectIdRecursive(item->child(childIndex), id))
        {
            return found;
        }
    }
    return nullptr;
}

QTreeWidgetItem* RobotArmParamsPanel::findItemBySceneObjectId(const QString& id) const
{
    if (!programTree_ || id.isEmpty())
    {
        return nullptr;
    }

    for (int index = 0; index < programTree_->topLevelItemCount(); ++index)
    {
        if (QTreeWidgetItem* found = findItemBySceneObjectIdRecursive(programTree_->topLevelItem(index), id))
        {
            return found;
        }
    }
    return nullptr;
}

QTreeWidgetItem* RobotArmParamsPanel::findItemByFlatIndex(int flatIndex) const
{
    if (!programTree_ || flatIndex < 0)
    {
        return nullptr;
    }

    const QVector<int> path = currentProgram().flatIndexToPath(flatIndex);
    return findItemByNodePath(path);
}

QTreeWidgetItem* RobotArmParamsPanel::findItemByNodePath(const QVector<int>& path) const
{
    if (!programTree_ || path.isEmpty())
    {
        return nullptr;
    }

    QTreeWidgetItem* item = nullptr;
    for (int index : path)
    {
        if (!item)
        {
            if (index < 0 || index >= programTree_->topLevelItemCount())
            {
                return nullptr;
            }
            item = programTree_->topLevelItem(index);
        }
        else
        {
            if (index < 0 || index >= item->childCount())
            {
                return nullptr;
            }
            item = item->child(index);
        }
    }
    return item;
}

void RobotArmParamsPanel::buildProgramTreeItems(
    QTreeWidgetItem* parentItem,
    const QVector<RobotProgramNode>& nodes,
    const QVector<int>& parentPathPrefix)
{
    for (int index = 0; index < nodes.size(); ++index)
    {
        const RobotProgramNode& node = nodes[index];
        QVector<int> path = parentPathPrefix;
        path.append(index);
        const int displayNumber = index + 1;
        const QString pathText = RobotRobotProgram::pathToString(path);

        if (node.isGroup())
        {
            auto* item = parentItem ? new QTreeWidgetItem(parentItem) : new QTreeWidgetItem(programTree_);
            item->setText(0, formatGroupSummary(node.groupName, displayNumber));
            item->setData(0, kRoleIsGroup, true);
            item->setData(0, kRoleNodePath, pathText);
            item->setExpanded(true);
            buildProgramTreeItems(item, node.children, path);
            continue;
        }

        const int flatIndex = currentProgram().pathToFlatIndex(path);
        const RobotMotionInstruction& instruction = node.instruction;
        auto* item = parentItem ? new QTreeWidgetItem(parentItem) : new QTreeWidgetItem(programTree_);
        item->setText(0, formatInstructionSummary(instruction, displayNumber));
        item->setData(0, kRoleInstructionIndex, flatIndex);
        item->setData(0, kRoleNodePath, pathText);
        item->setData(0, kRoleIsGroup, false);

        QString pointRole = QString::fromLatin1(kPointRoleTarget);
        if (robotInstructionIsLogic(instruction.type))
        {
            pointRole = QString::fromLatin1(kPointRoleLogic);
        }
        else if (instruction.type == RobotMotionInstructionType::Call)
        {
            pointRole = QString::fromLatin1(kPointRoleCall);
        }
        item->setData(0, kRolePointRole, pointRole);
        item->setData(0, kRoleSceneObjectId, instruction.sceneObjectId);

        if (instruction.type == RobotMotionInstructionType::Circular &&
            !instruction.viaSceneObjectId.isEmpty())
        {
            auto* viaItem = new QTreeWidgetItem(item);
            viaItem->setText(0, formatViaSummary(instruction));
            viaItem->setData(0, kRoleInstructionIndex, flatIndex);
            viaItem->setData(0, kRolePointRole, QString::fromLatin1(kPointRoleVia));
            viaItem->setData(0, kRoleSceneObjectId, instruction.viaSceneObjectId);
            viaItem->setData(0, kRoleNodePath, pathText);
            item->setExpanded(true);
        }
    }
}

void RobotArmParamsPanel::refreshInstructionLists()
{
    if (!programTree_)
    {
        return;
    }

    const int previousIndex = selectedInstructionIndex_;
    const QString previousId = programTree_->currentItem()
        ? programTree_->currentItem()->data(0, kRoleSceneObjectId).toString()
        : QString();
    const QVector<int> previousPath = nodePathFromItem(programTree_->currentItem());

    const QSignalBlocker blocker(programTree_);
    programTree_->clear();
    buildProgramTreeItems(nullptr, currentProgram().roots(), {});

    if (!previousId.isEmpty())
    {
        if (QTreeWidgetItem* previous = findItemBySceneObjectId(previousId))
        {
            programTree_->setCurrentItem(previous);
        }
    }
    else if (!previousPath.isEmpty())
    {
        if (QTreeWidgetItem* previous = findItemByNodePath(previousPath))
        {
            programTree_->setCurrentItem(previous);
        }
    }
    else if (previousIndex >= 0)
    {
        if (QTreeWidgetItem* previous = findItemByFlatIndex(previousIndex))
        {
            programTree_->setCurrentItem(previous);
        }
    }

    if (previousIndex >= 0 && previousIndex < currentProgram().instructionCount())
    {
        selectedInstructionIndex_ = previousIndex;
    }
}

void RobotArmParamsPanel::highlightPoseWaypoint(const QString& id)
{
    if (!programTree_)
    {
        return;
    }

    QTreeWidgetItem* item = findItemBySceneObjectId(id);
    if (!item)
    {
        return;
    }

    const QSignalBlocker blocker(programTree_);
    if (item->parent())
    {
        item->parent()->setExpanded(true);
    }
    programTree_->setCurrentItem(item);
    programTree_->scrollToItem(item);
}

void RobotArmParamsPanel::rebuildProgramTabs()
{
    if (!programTabs_)
    {
        return;
    }

    switchingProgramTab_ = true;
    const QSignalBlocker blocker(programTabs_);
    const QString previousActiveId = programSet_.activeProgramId();
    while (programTabs_->count() > 0)
    {
        QWidget* page = programTabs_->widget(0);
        programTabs_->removeTab(0);
        delete page;
    }

    for (const RobotArmProgramEntry& entry : programSet_.programs())
    {
        programTabs_->addTab(new QWidget(programTabs_), entry.name);
    }

    if (programTabs_->count() > 0)
    {
        const int tabIndex = programTabIndexForId(previousActiveId);
        programTabs_->setCurrentIndex(tabIndex >= 0 ? tabIndex : 0);
        programSet_.setActiveProgramId(programIdForTabIndex(programTabs_->currentIndex()));
        if (programTabs_->tabBar())
        {
            programTabs_->tabBar()->setTabButton(0, QTabBar::RightSide, nullptr);
        }
    }
    switchingProgramTab_ = false;
}

int RobotArmParamsPanel::programTabIndexForId(const QString& programId) const
{
    for (int index = 0; index < programSet_.programCount(); ++index)
    {
        if (programSet_.programs()[index].id == programId)
        {
            return index;
        }
    }
    return -1;
}

QString RobotArmParamsPanel::programIdForTabIndex(int tabIndex) const
{
    if (tabIndex < 0 || tabIndex >= programSet_.programCount())
    {
        return QString();
    }
    return programSet_.programs()[tabIndex].id;
}

void RobotArmParamsPanel::removeWaypointsForNode(const RobotProgramNode& node)
{
    if (node.isGroup())
    {
        for (const RobotProgramNode& child : node.children)
        {
            removeWaypointsForNode(child);
        }
        return;
    }

    removeWaypointForInstruction(node.instruction);
}

void RobotArmParamsPanel::removeWaypointsForProgram(const RobotRobotProgram& program)
{
    for (const RobotProgramNode& node : program.roots())
    {
        removeWaypointsForNode(node);
    }
}

void RobotArmParamsPanel::emitWaypointsForProgram(const RobotRobotProgram& program)
{
    if (!arm_)
    {
        return;
    }

    program.forEachInstructionNode([&](const RobotMotionInstruction& instruction, const QVector<int>&) {
        if (!robotInstructionIsMotion(instruction.type))
        {
            return;
        }
        if (!instruction.sceneObjectId.isEmpty())
        {
            emit poseWaypointAdded(
                instruction.sceneObjectId,
                instruction.name,
                waypointDisplayPose(instruction, instruction.target),
                arm_->id());
        }
        if (instruction.type == RobotMotionInstructionType::Circular &&
            !instruction.viaSceneObjectId.isEmpty())
        {
            emit poseWaypointAdded(
                instruction.viaSceneObjectId,
                instruction.name + QStringLiteral("_via"),
                waypointDisplayPose(instruction, instruction.via),
                arm_->id());
        }
    });
}

void RobotArmParamsPanel::refreshActiveProgramWaypoints()
{
    if (!arm_)
    {
        return;
    }

    for (const RobotArmProgramEntry& entry : programSet_.programs())
    {
        if (entry.id != programSet_.activeProgramId())
        {
            removeWaypointsForProgram(entry.program);
        }
    }

    const RobotArmProgramEntry* activeEntry = programSet_.activeEntry();
    if (!activeEntry)
    {
        return;
    }

    removeWaypointsForProgram(activeEntry->program);
    emitWaypointsForProgram(activeEntry->program);
}

void RobotArmParamsPanel::switchToProgramTab(const QString& programId, bool refreshWaypoints)
{
    if (programId.isEmpty() || !programSet_.findEntry(programId))
    {
        return;
    }

    programSet_.setActiveProgramId(programId);
    const int tabIndex = programTabIndexForId(programId);
    if (programTabs_ && tabIndex >= 0 && programTabs_->currentIndex() != tabIndex)
    {
        switchingProgramTab_ = true;
        programTabs_->setCurrentIndex(tabIndex);
        switchingProgramTab_ = false;
    }

    selectedInstructionIndex_ = -1;
    syncProgramToSimulator();
    refreshInstructionLists();
    if (refreshWaypoints)
    {
        refreshActiveProgramWaypoints();
    }
    notifyProgramChanged();
}

void RobotArmParamsPanel::onProgramTabChanged(int index)
{
    if (switchingProgramTab_ || index < 0)
    {
        return;
    }

    const QString programId = programIdForTabIndex(index);
    if (programId.isEmpty() || programId == programSet_.activeProgramId())
    {
        return;
    }

    switchToProgramTab(programId, true);
}

void RobotArmParamsPanel::onAddSubProgram()
{
    if (!arm_)
    {
        return;
    }

    QString newProgramId;
    if (!programSet_.addSubProgram(QString(), &newProgramId))
    {
        return;
    }

    RobotArmProgramEntry* entry = programSet_.findEntry(newProgramId);
    if (entry)
    {
        entry->name = tr("子程序 %1").arg(programSet_.programCount() - 1);
    }

    rebuildProgramTabs();
    switchToProgramTab(newProgramId, true);
}

void RobotArmParamsPanel::onProgramTabCloseRequested(int index)
{
    if (index <= 0)
    {
        return;
    }

    const QString programId = programIdForTabIndex(index);
    if (programId.isEmpty() || programId == RobotArmProgramSet::mainProgramId())
    {
        return;
    }

    const RobotArmProgramEntry* closingEntry = programSet_.findEntry(programId);
    if (closingEntry)
    {
        removeWaypointsForProgram(closingEntry->program);
    }

    QString error;
    if (!programSet_.removeProgram(programId, &error))
    {
        if (programStatusLabel_ && !error.isEmpty())
        {
            programStatusLabel_->setText(error);
        }
        return;
    }

    rebuildProgramTabs();
    switchToProgramTab(programSet_.activeProgramId(), false);
    notifyProgramChanged();
}

void RobotArmParamsPanel::onProgramTabContextMenu(const QPoint& position)
{
    if (!programTabs_)
    {
        return;
    }

    QTabBar* tabBar = programTabs_->tabBar();
    const int tabIndex = tabBar->tabAt(position);
    if (tabIndex < 0)
    {
        return;
    }

    QMenu menu(this);
    QAction* renameAction = menu.addAction(tr("重命名程序"));
    if (menu.exec(tabBar->mapToGlobal(position)) != renameAction)
    {
        return;
    }

    renameProgramAtTab(tabIndex);
}

void RobotArmParamsPanel::renameProgramAtTab(int tabIndex)
{
    if (!programTabs_)
    {
        return;
    }

    const QString programId = programIdForTabIndex(tabIndex);
    RobotArmProgramEntry* entry = programSet_.findEntry(programId);
    if (!entry)
    {
        return;
    }

    bool accepted = false;
    const QString newName = QInputDialog::getText(
        this,
        tr("重命名程序"),
        tr("程序名称："),
        QLineEdit::Normal,
        entry->name,
        &accepted);
    if (!accepted)
    {
        return;
    }

    const QString trimmedName = newName.trimmed();
    if (trimmedName.isEmpty())
    {
        if (programStatusLabel_)
        {
            programStatusLabel_->setText(tr("程序名称不能为空"));
        }
        return;
    }

    if (trimmedName == entry->name)
    {
        return;
    }

    entry->name = trimmedName;
    programTabs_->setTabText(tabIndex, trimmedName);
    notifyProgramChanged();
    if (programStatusLabel_)
    {
        programStatusLabel_->setText(tr("已重命名程序：%1").arg(trimmedName));
    }
}

void RobotArmParamsPanel::syncProgramToSimulator()
{
    if (programSimulator_)
    {
        programSimulator_->setProgramSet(programSet_);
        programSimulator_->setFrameSet(frameSet_);
        programSimulator_->setProgram(currentProgram());
    }
}

void RobotArmParamsPanel::backfillMotionInstructionFramesForPlay(RobotMotionInstruction& instruction) const
{
    if (!robotInstructionIsMotion(instruction.type) || !instruction.targetInUserFrame)
    {
        return;
    }

    if (instruction.userFrameEntryId.isEmpty())
    {
        instruction.userFrameEntryId = frameSet_.activeUserFrameId();
    }

    if (instruction.toolFrameEntryId.isEmpty())
    {
        instruction.toolFrameEntryId = frameSet_.activeToolFrameId();
    }
}

void RobotArmParamsPanel::backfillFrameInstructionForPlay(RobotMotionInstruction& instruction) const
{
    if (instruction.type == RobotMotionInstructionType::SetUserFrame)
    {
        if (instruction.frameEntryId.isEmpty() || !frameSet_.findEntry(instruction.frameEntryId))
        {
            instruction.frameEntryId = frameSet_.activeUserFrameId();
        }
        return;
    }

    if (instruction.type == RobotMotionInstructionType::SetToolFrame)
    {
        if (instruction.frameEntryId.isEmpty() || !frameSet_.findEntry(instruction.frameEntryId))
        {
            instruction.frameEntryId = frameSet_.activeToolFrameId();
        }
    }
}

void RobotArmParamsPanel::playProgram(const RobotArmProgramSet& programSet)
{
    if (!arm_ || !programSimulator_)
    {
        return;
    }
    const RobotRobotProgram& sourceProgram = programSet.activeProgram();
    if (sourceProgram.instructionCount() == 0)
    {
        programStatusLabel_->setText(tr("程序为空，请先添加指令"));
        return;
    }
    RobotRobotProgram program = sourceProgram;
    program.forEachInstructionNode([this](RobotMotionInstruction& instruction, const QVector<int>&) {
        backfillMotionInstructionFramesForPlay(instruction);
        backfillFrameInstructionForPlay(instruction);
    });
    emit simulationTrajectoryCleared();
    lastSimUiRefresh_ = {};
    programSimulator_->setProgramSet(programSet);
    programSimulator_->setFrameSet(frameSet_);
    programSimulator_->setProgram(program);
    if (!programSimulator_->play())
    {
        emit simulationStateChanged(false);
        return;
    }
    emit simulationStateChanged(true);
}

void RobotArmParamsPanel::onProgramPlayClicked()
{
    if (!arm_)
    {
        return;
    }
    // 程序和坐标系一起同步一次。notifyProgramChanged 会带上面板当前坐标系。
    notifyProgramChanged();
    emit playFromDataManagerRequested();
}

void RobotArmParamsPanel::onProgramPauseClicked()
{
    programSimulator_->pause();
    emit simulationStateChanged(false);
}

void RobotArmParamsPanel::onProgramStopClicked()
{
    // 先停录轨迹再复位关节，避免回程被画进轨迹线。
    emit simulationStateChanged(false);
    emit simulationTrajectoryCleared();
    programSimulator_->reset();
    refreshFromArm();
    onProgramInstructionIndexChanged(-1);
}

void RobotArmParamsPanel::onProgramSimulatorUpdated()
{
    if (!arm_)
    {
        return;
    }
    emit simulationViewportUpdate(arm_);

    const auto now = std::chrono::steady_clock::now();
    if (lastSimUiRefresh_.time_since_epoch().count() != 0 &&
        (now - lastSimUiRefresh_) < std::chrono::milliseconds(120))
    {
        return;
    }
    lastSimUiRefresh_ = now;
    refreshFromArm();
}

void RobotArmParamsPanel::onProgramInstructionIndexChanged(int index)
{
    if (!programTree_)
    {
        return;
    }

    std::function<void(QTreeWidgetItem*)> resetFont;
    resetFont = [&](QTreeWidgetItem* item) {
        if (!item)
        {
            return;
        }
        QFont font = item->font(0);
        font.setBold(false);
        item->setFont(0, font);
        for (int childIndex = 0; childIndex < item->childCount(); ++childIndex)
        {
            resetFont(item->child(childIndex));
        }
    };

    for (int row = 0; row < programTree_->topLevelItemCount(); ++row)
    {
        resetFont(programTree_->topLevelItem(row));
    }

    if (index >= 0)
    {
        if (QTreeWidgetItem* item = findItemByFlatIndex(index))
        {
            QFont font = item->font(0);
            font.setBold(true);
            item->setFont(0, font);
            programTree_->setCurrentItem(item);
            programTree_->scrollToItem(item);
        }
    }
}

void RobotArmParamsPanel::setPlaybackSpeed(double speed)
{
    if (programSimulator_)
    {
        programSimulator_->setPlaybackSpeed(speed);
    }
}

void RobotArmParamsPanel::onSimulationProgramFocusChanged(const QString& programId)
{
    if (programId.isEmpty() || !programSet_.findEntry(programId) || !programTabs_)
    {
        return;
    }

    switchingProgramTab_ = true;
    programSet_.setActiveProgramId(programId);
    const int tabIndex = programTabIndexForId(programId);
    if (tabIndex >= 0)
    {
        programTabs_->setCurrentIndex(tabIndex);
    }
    switchingProgramTab_ = false;
    refreshInstructionLists();
    onProgramInstructionIndexChanged(programSimulator_ ? programSimulator_->currentInstructionIndex() : -1);
}

void RobotArmParamsPanel::renameGroupAtPath(const QVector<int>& path)
{
    RobotProgramNode* node = currentProgram().nodeAt(path);
    if (!node || !node->isGroup())
    {
        return;
    }

    bool ok = false;
    const QString newName = QInputDialog::getText(
        this,
        tr("重命名分组"),
        tr("分组名称："),
        QLineEdit::Normal,
        node->groupName,
        &ok);
    if (!ok || newName.trimmed().isEmpty())
    {
        return;
    }

    node->groupName = newName.trimmed();
    refreshInstructionLists();
    notifyProgramChanged();
    if (programStatusLabel_)
    {
        programStatusLabel_->setText(tr("已重命名分组：%1").arg(node->groupName));
    }
}

void RobotArmParamsPanel::onExportProgramClicked()
{
    if (!arm_)
    {
        if (programStatusLabel_)
        {
            programStatusLabel_->setText(tr("请先选择机械臂。"));
        }
        return;
    }
    emit exportProgramRequested();
}

void RobotArmParamsPanel::onRenameGroupRequested()
{
    if (renameGroupPath_.isEmpty())
    {
        return;
    }
    renameGroupAtPath(renameGroupPath_);
    renameGroupPath_.clear();
}

bool RobotArmParamsPanel::dropTargetForPos(
    const QPoint& viewportPos,
    QVector<int>* outParentPath,
    int* outInsertIndex,
    bool* outDropInsideGroup) const
{
    if (!programTree_ || !outParentPath || !outInsertIndex || !outDropInsideGroup)
    {
        return false;
    }

    *outDropInsideGroup = false;
    QTreeWidgetItem* item = programTree_->itemAt(viewportPos);
    if (!item)
    {
        *outParentPath = {};
        *outInsertIndex = programTree_->topLevelItemCount();
        return true;
    }

    if (item->data(0, kRolePointRole).toString() == QLatin1String(kPointRoleVia))
    {
        item = item->parent();
    }

    if (item && item->data(0, kRoleIsGroup).toBool())
    {
        const QRect itemRect = programTree_->visualItemRect(item);
        const int edge = qMax(4, itemRect.height() / 6);
        if (viewportPos.y() > itemRect.top() + edge && viewportPos.y() < itemRect.bottom() - edge)
        {
            *outParentPath = nodePathFromItem(item);
            *outInsertIndex = item->childCount();
            *outDropInsideGroup = true;
            return true;
        }
    }

    QTreeWidgetItem* parentItem = item->parent();
    *outParentPath = parentItem ? nodePathFromItem(parentItem) : QVector<int>{};
    const int siblingIndex = parentItem ? parentItem->indexOfChild(item) : programTree_->indexOfTopLevelItem(item);
    const QRect itemRect = programTree_->visualItemRect(item);
    *outInsertIndex = viewportPos.y() < itemRect.center().y() ? siblingIndex : siblingIndex + 1;
    return true;
}

void RobotArmParamsPanel::startInstructionDrag(const QVector<int>& sourcePath)
{
    if (!programTree_ || sourcePath.isEmpty())
    {
        return;
    }

    auto* mime = new QMimeData;
    mime->setData(
        QString::fromLatin1(kNodePathMime),
        RobotRobotProgram::pathToString(sourcePath).toUtf8());
    auto* drag = new QDrag(programTree_);
    drag->setMimeData(mime);
    drag->exec(Qt::MoveAction);
}

void RobotArmParamsPanel::finishInstructionDrop(const QVector<int>& sourcePath, const QPoint& viewportPos)
{
    QVector<int> parentPath;
    int insertIndex = 0;
    bool dropInsideGroup = false;
    if (!dropTargetForPos(viewportPos, &parentPath, &insertIndex, &dropInsideGroup))
    {
        return;
    }

    Q_UNUSED(dropInsideGroup);
    if (!currentProgram().moveNode(sourcePath, parentPath, insertIndex))
    {
        return;
    }

    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

bool RobotArmParamsPanel::eventFilter(QObject* watched, QEvent* event)
{
    if (!programTree_ || watched != programTree_->viewport())
    {
        return QWidget::eventFilter(watched, event);
    }

    switch (event->type())
    {
    case QEvent::MouseButtonPress:
    {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if (mouseEvent->button() == Qt::LeftButton)
        {
            dragStartPos_ = mouseEvent->pos();
            QTreeWidgetItem* item = programTree_->itemAt(mouseEvent->pos());
            if (!item)
            {
                clearInstructionSelection();
                return false;
            }
            if (item &&
                item->data(0, kRolePointRole).toString() == QLatin1String(kPointRoleVia))
            {
                item = item->parent();
            }
            dragSourcePath_ = item ? nodePathFromItem(item) : QVector<int>{};
        }
        break;
    }
    case QEvent::MouseMove:
    {
        auto* mouseEvent = static_cast<QMouseEvent*>(event);
        if ((mouseEvent->buttons() & Qt::LeftButton) && !dragSourcePath_.isEmpty())
        {
            if ((mouseEvent->pos() - dragStartPos_).manhattanLength() >= kDragThreshold)
            {
                const QVector<int> sourcePath = dragSourcePath_;
                dragSourcePath_.clear();
                startInstructionDrag(sourcePath);
                return true;
            }
        }
        break;
    }
    case QEvent::MouseButtonRelease:
        dragSourcePath_.clear();
        break;
    case QEvent::DragEnter:
    {
        auto* dragEvent = static_cast<QDragEnterEvent*>(event);
        if (dragEvent->mimeData() &&
            dragEvent->mimeData()->hasFormat(QString::fromLatin1(kNodePathMime)))
        {
            dragEvent->acceptProposedAction();
            return true;
        }
        break;
    }
    case QEvent::DragMove:
    {
        auto* dragEvent = static_cast<QDragMoveEvent*>(event);
        if (dragEvent->mimeData() &&
            dragEvent->mimeData()->hasFormat(QString::fromLatin1(kNodePathMime)))
        {
            dragEvent->acceptProposedAction();
            return true;
        }
        break;
    }
    case QEvent::Drop:
    {
        auto* dropEvent = static_cast<QDropEvent*>(event);
        if (!dropEvent->mimeData() ||
            !dropEvent->mimeData()->hasFormat(QString::fromLatin1(kNodePathMime)))
        {
            break;
        }

        const QVector<int> sourcePath = RobotRobotProgram::pathFromString(
            QString::fromUtf8(dropEvent->mimeData()->data(QString::fromLatin1(kNodePathMime))));
        finishInstructionDrop(sourcePath, dropEvent->pos());
        dropEvent->acceptProposedAction();
        return true;
    }
    default:
        break;
    }

    return QWidget::eventFilter(watched, event);
}

void RobotArmParamsPanel::setLogicIoHandler(RobotProgramSimulator::LogicIoHandler handler)
{
    if (programSimulator_)
    {
        programSimulator_->setLogicIoHandler(std::move(handler));
    }
}

void RobotArmParamsPanel::restoreFrameSet(const RobotArmFrameSet& frameSet)
{
    frameSet_ = frameSet;
    refreshFrameCombos();
}

void RobotArmParamsPanel::updateArmContentVisibility()
{
    if (!contentStack_)
    {
        return;
    }
    contentStack_->setCurrentWidget(arm_ ? contentPage_ : emptyPage_);
}

QString RobotArmParamsPanel::formatFrameEntryLabel(const RobotArmFrameEntry& entry) const
{
    const QString prefix = entry.kind == RobotArmFrameKind::User ? QStringLiteral("UF") : QStringLiteral("UT");
    return QStringLiteral("%1 (%2%3)").arg(entry.name).arg(prefix).arg(entry.controllerIndex);
}

void RobotArmParamsPanel::refreshFrameCombos()
{
    if (!userFrameCombo_ || !toolFrameCombo_)
    {
        return;
    }

    const QString previousUserId = frameSet_.activeUserFrameId();
    const QString previousToolId = frameSet_.activeToolFrameId();
    const QSignalBlocker userBlocker(userFrameCombo_);
    const QSignalBlocker toolBlocker(toolFrameCombo_);
    userFrameCombo_->clear();
    toolFrameCombo_->clear();

    for (const RobotArmFrameEntry& entry : frameSet_.entriesByKind(RobotArmFrameKind::User))
    {
        userFrameCombo_->addItem(formatFrameEntryLabel(entry), entry.id);
    }
    for (const RobotArmFrameEntry& entry : frameSet_.entriesByKind(RobotArmFrameKind::Tool))
    {
        toolFrameCombo_->addItem(formatFrameEntryLabel(entry), entry.id);
    }

    const int userIndex = userFrameCombo_->findData(previousUserId);
    if (userIndex >= 0)
    {
        userFrameCombo_->setCurrentIndex(userIndex);
    }
    const int toolIndex = toolFrameCombo_->findData(previousToolId);
    if (toolIndex >= 0)
    {
        toolFrameCombo_->setCurrentIndex(toolIndex);
    }

    syncFrameVisibleButton(
        userFrameVisibleButton_,
        frameSet_.findEntry(frameSet_.activeUserFrameId()));
    syncFrameVisibleButton(
        toolFrameVisibleButton_,
        frameSet_.findEntry(frameSet_.activeToolFrameId()));
}

void RobotArmParamsPanel::syncFrameVisibleButton(
    QToolButton* button,
    const RobotArmFrameEntry* entry)
{
    if (!button)
    {
        return;
    }
    const QSignalBlocker blocker(button);
    if (!entry)
    {
        button->setChecked(true);
        button->setEnabled(false);
        return;
    }
    button->setEnabled(true);
    button->setChecked(entry->visibleInViewport);
}

void RobotArmParamsPanel::setFrameVisible(RobotArmFrameKind kind, bool visible)
{
    const QString frameId = kind == RobotArmFrameKind::User ? frameSet_.activeUserFrameId()
                                                            : frameSet_.activeToolFrameId();
    RobotArmFrameEntry* entry = frameSet_.findEntry(frameId);
    if (!entry)
    {
        return;
    }
    entry->visibleInViewport = visible;
    notifyFrameSetChanged();
}

void RobotArmParamsPanel::onUserFrameVisibleToggled(bool checked)
{
    setFrameVisible(RobotArmFrameKind::User, checked);
}

void RobotArmParamsPanel::onToolFrameVisibleToggled(bool checked)
{
    setFrameVisible(RobotArmFrameKind::Tool, checked);
}

void RobotArmParamsPanel::notifyFrameSetChanged()
{
    emit frameSetChanged(frameSet_);
}

void RobotArmParamsPanel::applyFrameInstructionEdit(
    int index,
    const RobotMotionInstruction& edited)
{
    if (!currentProgram().mutateInstructionAtFlatIndex(index, [&](RobotMotionInstruction& instruction) {
            if (instruction.type != RobotMotionInstructionType::SetUserFrame &&
                instruction.type != RobotMotionInstructionType::SetToolFrame)
            {
                return;
            }
            if (edited.type != instruction.type)
            {
                return;
            }
            instruction.name = edited.name;
            instruction.frameEntryId = edited.frameEntryId;
            instruction.durationMs = std::max(100, edited.durationMs);
        }))
    {
        return;
    }

    selectedInstructionIndex_ = index;
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
    if (programStatusLabel_)
    {
        const RobotArmFrameEntry* entry = frameSet_.findEntry(edited.frameEntryId);
        programStatusLabel_->setText(
            tr("已更新 %1 → %2")
                .arg(robotMotionInstructionTypeLabel(edited.type),
                     entry ? entry->name : edited.frameEntryId));
    }
}

void RobotArmParamsPanel::applyArmFrameEdit(const RobotArmFrameEntry& edited)
{
    RobotArmFrameEntry* entry = frameSet_.findEntry(edited.id);
    if (!entry)
    {
        return;
    }

    *entry = edited;
    entry->id = edited.id;
    entry->kind = edited.kind;
    if (RobotArmFrameKinematics::isDefaultToolFrame(*entry))
    {
        entry->poseInFlange = Pose6d{};
        entry->poseInWorld = Pose6d{};
    }
    refreshFrameCombos();
    refreshInstructionLists();
    notifyFrameSetChanged();
    if (programStatusLabel_)
    {
        programStatusLabel_->setText(tr("已更新坐标系: %1").arg(entry->name));
    }
}

void RobotArmParamsPanel::addUserFrame()
{
    RobotArmFrameEntry entry;
    entry.kind = RobotArmFrameKind::User;
    entry.name = QStringLiteral("User%1").arg(frameSet_.entriesByKind(RobotArmFrameKind::User).size());
    entry.controllerIndex = frameSet_.nextControllerIndex(RobotArmFrameKind::User);
    QString error;
    if (!frameSet_.addEntry(entry, &error))
    {
        if (programStatusLabel_)
        {
            programStatusLabel_->setText(error);
        }
        return;
    }
    notifyFrameSetChanged();
    refreshFrameCombos();
    if (userFrameCombo_ && userFrameCombo_->count() > 0)
    {
        userFrameCombo_->setCurrentIndex(userFrameCombo_->count() - 1);
    }
    if (const RobotArmFrameEntry* added = frameSet_.findEntry(frameSet_.activeUserFrameId()))
    {
        selectedFrameId_ = added->id;
        emit armFrameActivateRequested(*added);
    }
}

void RobotArmParamsPanel::addToolFrame()
{
    RobotArmFrameEntry entry;
    entry.kind = RobotArmFrameKind::Tool;
    entry.name = QStringLiteral("Tool%1").arg(frameSet_.entriesByKind(RobotArmFrameKind::Tool).size());
    entry.controllerIndex = frameSet_.nextControllerIndex(RobotArmFrameKind::Tool);
    QString error;
    if (!frameSet_.addEntry(entry, &error))
    {
        if (programStatusLabel_)
        {
            programStatusLabel_->setText(error);
        }
        return;
    }
    notifyFrameSetChanged();
    refreshFrameCombos();
    if (toolFrameCombo_ && toolFrameCombo_->count() > 0)
    {
        toolFrameCombo_->setCurrentIndex(toolFrameCombo_->count() - 1);
    }
    if (const RobotArmFrameEntry* added = frameSet_.findEntry(frameSet_.activeToolFrameId()))
    {
        selectedFrameId_ = added->id;
        emit armFrameActivateRequested(*added);
    }
}

void RobotArmParamsPanel::removeSelectedUserFrame()
{
    if (!userFrameCombo_ || userFrameCombo_->currentIndex() < 0)
    {
        return;
    }
    const QString frameId = userFrameCombo_->currentData().toString();
    QString error;
    if (!frameSet_.removeEntry(frameId, &error))
    {
        if (programStatusLabel_)
        {
            programStatusLabel_->setText(error);
        }
        return;
    }
    refreshFrameCombos();
    refreshInstructionLists();
    notifyFrameSetChanged();
}

void RobotArmParamsPanel::removeSelectedToolFrame()
{
    if (!toolFrameCombo_ || toolFrameCombo_->currentIndex() < 0)
    {
        return;
    }
    const QString frameId = toolFrameCombo_->currentData().toString();
    QString error;
    if (!frameSet_.removeEntry(frameId, &error))
    {
        if (programStatusLabel_)
        {
            programStatusLabel_->setText(error);
        }
        return;
    }
    refreshFrameCombos();
    refreshInstructionLists();
    notifyFrameSetChanged();
}

void RobotArmParamsPanel::onUserFrameComboChanged(int index)
{
    if (index < 0 || !userFrameCombo_)
    {
        return;
    }
    const QString frameId = userFrameCombo_->currentData().toString();
    const RobotArmFrameEntry* entry = frameSet_.findEntry(frameId);
    if (!entry)
    {
        return;
    }
    selectedFrameId_ = frameId;
    frameSet_.setActiveUserFrameId(frameId);
    syncFrameVisibleButton(userFrameVisibleButton_, entry);
    notifyFrameSetChanged();
    emit armFrameActivateRequested(*entry);
}

void RobotArmParamsPanel::onToolFrameComboChanged(int index)
{
    if (index < 0 || !toolFrameCombo_)
    {
        return;
    }
    const QString frameId = toolFrameCombo_->currentData().toString();
    const RobotArmFrameEntry* entry = frameSet_.findEntry(frameId);
    if (!entry)
    {
        return;
    }
    selectedFrameId_ = frameId;
    frameSet_.setActiveToolFrameId(frameId);
    syncFrameVisibleButton(toolFrameVisibleButton_, entry);
    notifyFrameSetChanged();
    emit armFrameActivateRequested(*entry);
}

void RobotArmParamsPanel::selectUserFrame(const QString& frameId)
{
    const RobotArmFrameEntry* entry = frameSet_.findEntry(frameId);
    if (!entry)
    {
        return;
    }
    selectedFrameId_ = frameId;
    frameSet_.setActiveUserFrameId(frameId);
    if (userFrameCombo_)
    {
        const QSignalBlocker blocker(userFrameCombo_);
        const int comboIndex = userFrameCombo_->findData(frameId);
        if (comboIndex >= 0)
        {
            userFrameCombo_->setCurrentIndex(comboIndex);
        }
    }
    notifyFrameSetChanged();
    emit armFrameActivateRequested(*entry);
}

void RobotArmParamsPanel::selectToolFrame(const QString& frameId)
{
    const RobotArmFrameEntry* entry = frameSet_.findEntry(frameId);
    if (!entry)
    {
        return;
    }
    selectedFrameId_ = frameId;
    frameSet_.setActiveToolFrameId(frameId);
    if (toolFrameCombo_)
    {
        const QSignalBlocker blocker(toolFrameCombo_);
        const int comboIndex = toolFrameCombo_->findData(frameId);
        if (comboIndex >= 0)
        {
            toolFrameCombo_->setCurrentIndex(comboIndex);
        }
    }
    notifyFrameSetChanged();
    emit armFrameActivateRequested(*entry);
}
