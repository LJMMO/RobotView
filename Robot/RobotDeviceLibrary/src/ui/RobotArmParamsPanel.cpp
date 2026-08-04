#include "ui/RobotArmParamsPanel.h"

#include "core/RobotTransform3d.h"
#include "core/RobotTypes.h"
#include "device/RobotArmDevice.h"
#include "io/RobotAppLogger.h"
#include "simulation/RobotProgramSimulator.h"

#include <QComboBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QIcon>
#include <QLabel>
#include <QMenu>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QSlider>
#include <QSignalBlocker>
#include <QTabWidget>
#include <QToolButton>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QUuid>
#include <QVariant>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace
{
    constexpr int kSliderScale = 1000;
    constexpr double kMetersToMillimeters = 1000.0;
    constexpr int kInstructionIconSize = 48;
    constexpr double kArcViaOffsetMeters = 0.12;
    constexpr int kRoleInstructionIndex = Qt::UserRole;
    constexpr int kRolePointRole = Qt::UserRole + 1;
    constexpr int kRoleSceneObjectId = Qt::UserRole + 2;
    const char* kPointRoleTarget = "target";
    const char* kPointRoleVia = "via";
    const char* kPointRoleLogic = "logic";

    double metersToMillimeters(double meters)
    {
        return meters * kMetersToMillimeters;
    }

    QPixmap makeInstructionIcon(RobotMotionInstructionType type)
    {
        QPixmap pixmap(kInstructionIconSize, kInstructionIconSize);
        pixmap.fill(Qt::transparent);

        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing, true);

        const QRectF bounds(4.0, 4.0, kInstructionIconSize - 8.0, kInstructionIconSize - 8.0);
        painter.setBrush(QColor(236, 240, 245));
        painter.setPen(QPen(QColor(170, 178, 188), 1.2));
        painter.drawRoundedRect(bounds, 8.0, 8.0);

        QPen stroke(QColor(55, 72, 96), 2.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
        painter.setPen(stroke);
        painter.setBrush(Qt::NoBrush);

        switch (type)
        {
        case RobotMotionInstructionType::P2P:
        {
            painter.setBrush(QColor(55, 72, 96));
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
        case RobotMotionInstructionType::AttachFrame:
        {
            painter.drawRect(QRectF(12.0, 12.0, 12.0, 12.0));
            painter.drawRect(QRectF(24.0, 24.0, 12.0, 12.0));
            painter.drawLine(QPointF(24.0, 18.0), QPointF(24.0, 24.0));
            painter.drawLine(QPointF(18.0, 24.0), QPointF(24.0, 24.0));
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
        case RobotMotionInstructionType::AttachFrame:
            return QStringLiteral("RobWork 挂接坐标系");
        }
        return robotMotionInstructionTypeLabel(type);
    }
}

RobotArmParamsPanel::RobotArmParamsPanel(QWidget* parent)
    : QWidget(parent)
    , programSimulator_(new RobotProgramSimulator(this))
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(8);

    titleLabel_ = new QLabel(tr("未选择设备"));
    titleLabel_->setWordWrap(true);
    layout->addWidget(titleLabel_);

    endEffectorLabel_ = new QLabel;
    endEffectorLabel_->setWordWrap(true);
    layout->addWidget(endEffectorLabel_);

    tabWidget_ = new QTabWidget;
    jointsPage_ = new QWidget;
    jointsLayout_ = new QVBoxLayout(jointsPage_);
    jointsLayout_->setContentsMargins(4, 4, 4, 4);
    tabWidget_->addTab(jointsPage_, tr("关节"));

    instructionPage_ = new QWidget;
    auto* instructionLayout = new QVBoxLayout(instructionPage_);

    instructionCategoryCombo_ = new QComboBox;
    instructionCategoryCombo_->addItem(
        robotInstructionCategoryLabel(RobotInstructionCategory::Motion),
        static_cast<int>(RobotInstructionCategory::Motion));
    instructionCategoryCombo_->addItem(
        robotInstructionCategoryLabel(RobotInstructionCategory::Logic),
        static_cast<int>(RobotInstructionCategory::Logic));
    auto* categoryForm = new QFormLayout;
    categoryForm->addRow(tr("指令类型"), instructionCategoryCombo_);
    instructionLayout->addLayout(categoryForm);

    auto* paletteCaption = new QLabel(tr("指令"));
    paletteCaption->setStyleSheet(QStringLiteral("font-weight: bold;"));
    instructionLayout->addWidget(paletteCaption);

    instructionPaletteFrame_ = new QFrame;
    instructionPaletteFrame_->setFrameShape(QFrame::StyledPanel);
    instructionPaletteFrame_->setStyleSheet(
        QStringLiteral("QFrame { background: #f6f7f9; border: 1px solid #d7dbe2; border-radius: 6px; }"));
    instructionPaletteLayout_ = new QHBoxLayout(instructionPaletteFrame_);
    instructionPaletteLayout_->setContentsMargins(8, 8, 8, 8);
    instructionPaletteLayout_->setSpacing(10);
    instructionLayout->addWidget(instructionPaletteFrame_);

    auto* programCaption = new QLabel(tr("程序"));
    programCaption->setStyleSheet(QStringLiteral("font-weight: bold;"));
    instructionLayout->addWidget(programCaption);

    programTree_ = new QTreeWidget;
    programTree_->setHeaderHidden(true);
    programTree_->setRootIsDecorated(true);
    programTree_->setUniformRowHeights(true);
    programTree_->setAnimated(true);
    programTree_->setExpandsOnDoubleClick(false);
    programTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    programTree_->header()->setStretchLastSection(true);
    instructionLayout->addWidget(programTree_, 1);

    programStatusLabel_ = new QLabel(tr("就绪"));
    programStatusLabel_->setWordWrap(true);
    instructionLayout->addWidget(programStatusLabel_);
    tabWidget_->addTab(instructionPage_, tr("指令"));

    layout->addWidget(tabWidget_, 1);

    connect(
        instructionCategoryCombo_,
        QOverload<int>::of(&QComboBox::currentIndexChanged),
        this,
        &RobotArmParamsPanel::onInstructionCategoryChanged);
    connect(programTree_, &QTreeWidget::customContextMenuRequested, this, &RobotArmParamsPanel::onProgramListContextMenu);
    connect(programTree_, &QTreeWidget::itemClicked, this, &RobotArmParamsPanel::onProgramTreeItemClicked);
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
    connect(programSimulator_, &RobotProgramSimulator::playbackFinished, this, [this]() {
        emit simulationStateChanged(false);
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

    rebuildInstructionPalette();
}

void RobotArmParamsPanel::bindArm(const std::shared_ptr<RobotArmDevice>& arm)
{
    if (arm_ == arm)
    {
        refreshFromArm();
        return;
    }

    onClearInstructions();
    arm_ = arm;
    programSimulator_->bindArm(arm_);
    rebuildJointControls();
    refreshFromArm();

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
    program_ = program;
    syncProgramToSimulator();
    refreshInstructionLists();
}

void RobotArmParamsPanel::applyPoseWaypointTransform(
    const QString& id,
    const Pose6d& poseMeters,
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
    for (RobotMotionInstruction& instruction : program_.instructions())
    {
        if (instruction.sceneObjectId == id)
        {
            instruction.target = poseMeters;
            changed = true;
        }
        if (instruction.viaSceneObjectId == id)
        {
            instruction.via = poseMeters;
            changed = true;
        }
    }

    if (!changed)
    {
        return;
    }

    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

void RobotArmParamsPanel::clearArm()
{
    onClearInstructions();
    arm_.reset();
    programSimulator_->bindArm(nullptr);
    titleLabel_->setText(tr("未选择设备"));
    endEffectorLabel_->clear();
    clearJointControlsLayout();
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

    titleLabel_->setText(tr("当前设备：%1").arg(arm_->name()));
    updateEndEffectorLabels();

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

void RobotArmParamsPanel::updateEndEffectorLabels()
{
    if (!arm_)
    {
        return;
    }
    const Pose6d pose = arm_->endEffectorPose();
    endEffectorLabel_->setText(
        tr("末端 (FK): X=%1 Y=%2 Z=%3 mm; Rx=%4 Ry=%5 Rz=%6°")
            .arg(metersToMillimeters(pose.x), 0, 'f', 2)
            .arg(metersToMillimeters(pose.y), 0, 'f', 2)
            .arg(metersToMillimeters(pose.z), 0, 'f', 2)
            .arg(pose.rx, 0, 'f', 2)
            .arg(pose.ry, 0, 'f', 2)
            .arg(pose.rz, 0, 'f', 2));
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
    updateEndEffectorLabels();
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
            RobotMotionInstructionType::AttachFrame};
    }
    else
    {
        types = {
            RobotMotionInstructionType::P2P,
            RobotMotionInstructionType::Linear,
            RobotMotionInstructionType::Circular};
    }

    for (RobotMotionInstructionType type : types)
    {
        auto* button = new QToolButton(instructionPaletteFrame_);
        button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
        button->setIcon(QIcon(makeInstructionIcon(type)));
        button->setIconSize(QSize(kInstructionIconSize, kInstructionIconSize));
        button->setText(robotMotionInstructionTypeLabel(type));
        button->setFixedSize(88, 78);
        button->setAutoRaise(true);
        button->setProperty("instructionType", static_cast<int>(type));
        button->setToolTip(tr("添加 %1 指令").arg(robotMotionInstructionTypeLabel(type)));
        connect(button, &QToolButton::clicked, this, &RobotArmParamsPanel::onInstructionToolClicked);
        instructionPaletteLayout_->addWidget(button);
    }
    instructionPaletteLayout_->addStretch();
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
        instruction.target,
        arm_->id());

    if (instruction.type == RobotMotionInstructionType::Circular)
    {
        instruction.viaSceneObjectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        emit poseWaypointAdded(
            instruction.viaSceneObjectId,
            instruction.name + QStringLiteral("_via"),
            instruction.via,
            arm_->id());
    }
}

int RobotArmParamsPanel::appendLinearPoses(const std::vector<Pose6d>& posesMeters)
{
    if (!arm_ || posesMeters.empty())
    {
        return 0;
    }

    const int startCount = program_.instructionCount();
    for (const Pose6d& pose : posesMeters)
    {
        RobotMotionInstruction instruction;
        instruction.type = RobotMotionInstructionType::Linear;
        instruction.name = QStringLiteral("%1_%2")
            .arg(robotMotionInstructionTypeLabel(RobotMotionInstructionType::Linear))
            .arg(program_.instructionCount() + 1);
        instruction.target = pose;
        attachInstructionPoseWaypoints(instruction);
        program_.addInstruction(instruction);
    }

    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();

    const int newIndex = program_.instructionCount() - 1;
    if (programTree_ && newIndex >= 0 && newIndex < programTree_->topLevelItemCount())
    {
        programTree_->setCurrentItem(programTree_->topLevelItem(newIndex));
    }
    activateInstructionProperties(newIndex);
    return program_.instructionCount() - startCount;
}

void RobotArmParamsPanel::addInstructionOfType(RobotMotionInstructionType type)
{
    if (!arm_)
    {
        return;
    }

    RobotMotionInstruction instruction;
    instruction.type = type;
    instruction.name = QStringLiteral("%1_%2")
        .arg(robotMotionInstructionTypeLabel(type))
        .arg(program_.instructionCount() + 1);

    if (robotInstructionIsMotion(type))
    {
        instruction.target = currentEndEffectorPose();
        if (type == RobotMotionInstructionType::Circular)
        {
            // Circular 只存：via（中间点）+ target（终点）。
            // 仿真起点取上一条运动终点，无则当前末端。
            Pose6d startPose = currentEndEffectorPose();
            for (int index = program_.instructionCount() - 1; index >= 0; --index)
            {
                const RobotMotionInstruction& previous = program_.instructions()[index];
                if (robotInstructionIsMotion(previous.type))
                {
                    startPose = previous.target;
                    break;
                }
            }
            // 默认拉开终点，避免三点几乎共线；via 侧向偏移形成可见弯弧。
            const double dx = instruction.target.x - startPose.x;
            const double dy = instruction.target.y - startPose.y;
            const double dz = instruction.target.z - startPose.z;
            if ((dx * dx + dy * dy + dz * dz) < 1.0e-4)
            {
                instruction.target.x += 0.20;
            }
            instruction.via.x = 0.5 * (startPose.x + instruction.target.x);
            instruction.via.y = 0.5 * (startPose.y + instruction.target.y);
            instruction.via.z = 0.5 * (startPose.z + instruction.target.z);
            instruction.via.rx = 0.5 * (startPose.rx + instruction.target.rx);
            instruction.via.ry = 0.5 * (startPose.ry + instruction.target.ry);
            instruction.via.rz = 0.5 * (startPose.rz + instruction.target.rz);
            instruction.via.y += kArcViaOffsetMeters;
        }
        attachInstructionPoseWaypoints(instruction);
    }
    else
    {
        // 逻辑指令：无三维点位，但分配稳定 id，挂到数据管理器「轨迹点」。
        instruction.sceneObjectId = QUuid::createUuid().toString(QUuid::WithoutBraces);
        switch (type)
        {
        case RobotMotionInstructionType::Wait:
            instruction.durationMs = 2000;
            break;
        case RobotMotionInstructionType::On:
            instruction.durationMs = 200;
            instruction.actionSignal = QStringLiteral("DO1");
            break;
        case RobotMotionInstructionType::Off:
            instruction.durationMs = 200;
            instruction.actionSignal = QStringLiteral("DO1");
            break;
        case RobotMotionInstructionType::AttachFrame:
            instruction.durationMs = 200;
            instruction.attachFrameId = QStringLiteral("tool");
            instruction.attachParentId = QStringLiteral("flange");
            break;
        default:
            break;
        }
    }

    program_.addInstruction(instruction);
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();

    const int newIndex = program_.instructionCount() - 1;
    if (programTree_ && newIndex >= 0 && newIndex < programTree_->topLevelItemCount())
    {
        programTree_->setCurrentItem(programTree_->topLevelItem(newIndex));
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

void RobotArmParamsPanel::removeInstructionAt(int index)
{
    if (index < 0 || index >= program_.instructionCount())
    {
        return;
    }

    if (selectedInstructionIndex_ == index)
    {
        selectedInstructionIndex_ = -1;
    }
    else if (selectedInstructionIndex_ > index)
    {
        --selectedInstructionIndex_;
    }

    removeWaypointForInstruction(program_.instructions()[index]);
    program_.removeInstruction(index);
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

void RobotArmParamsPanel::onProgramListContextMenu(const QPoint& position)
{
    if (!programTree_)
    {
        return;
    }

    QTreeWidgetItem* item = programTree_->itemAt(position);
    QMenu menu(this);
    QAction* deleteAction = menu.addAction(tr("删除指令"));
    deleteAction->setEnabled(item != nullptr);
    QAction* clearAction = menu.addAction(tr("清空程序"));
    clearAction->setEnabled(program_.instructionCount() > 0);

    QAction* chosen = menu.exec(programTree_->viewport()->mapToGlobal(position));
    if (chosen == deleteAction && item != nullptr)
    {
        removeInstructionAt(instructionIndexFromItem(item));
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
        instructionIndex < program_.instructionCount() &&
        robotInstructionIsMotion(program_.instructions()[instructionIndex].type))
    {
        emit poseWaypointActivateRequested(sceneObjectId);
    }

    if (!arm_ || (programSimulator_ && programSimulator_->isPlaying()))
    {
        return;
    }

    const QString pointRole = item->data(0, kRolePointRole).toString();
    if (pointRole == QLatin1String(kPointRoleLogic))
    {
        return;
    }

    if (instructionIndex < 0 || instructionIndex >= program_.instructionCount())
    {
        return;
    }

    const RobotMotionInstruction& instruction = program_.instructions()[instructionIndex];
    if (!robotInstructionIsMotion(instruction.type))
    {
        return;
    }

    const Pose6d& targetPose =
        (pointRole == QLatin1String(kPointRoleVia)) ? instruction.via : instruction.target;
    QString ikError;
    if (!arm_->computeInverseKinematics(RobotTransform3d::fromPose(targetPose), &ikError))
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

void RobotArmParamsPanel::onClearInstructions()
{
    for (int index = 0; index < program_.instructionCount(); ++index)
    {
        removeWaypointForInstruction(program_.instructions()[index]);
    }
    program_.clear();
    selectedInstructionIndex_ = -1;
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
}

void RobotArmParamsPanel::activateInstructionProperties(int instructionIndex)
{
    if (instructionIndex < 0 || instructionIndex >= program_.instructionCount())
    {
        selectedInstructionIndex_ = -1;
        return;
    }

    selectedInstructionIndex_ = instructionIndex;
    const RobotMotionInstruction& instruction = program_.instructions()[instructionIndex];
    if (robotInstructionIsLogic(instruction.type))
    {
        emit logicInstructionActivateRequested(instructionIndex, instruction);
    }
}

void RobotArmParamsPanel::applyLogicInstructionEdit(
    int index,
    const RobotMotionInstruction& edited)
{
    if (index < 0 || index >= program_.instructionCount())
    {
        return;
    }

    RobotMotionInstruction& instruction = program_.instructions()[index];
    if (!robotInstructionIsLogic(instruction.type) || instruction.type != edited.type)
    {
        return;
    }

    instruction.name = edited.name;
    instruction.durationMs = std::max(100, edited.durationMs);
    instruction.actionSignal = edited.actionSignal;
    instruction.attachFrameId = edited.attachFrameId;
    instruction.attachParentId = edited.attachParentId;

    selectedInstructionIndex_ = index;
    syncProgramToSimulator();
    refreshInstructionLists();
    notifyProgramChanged();
    if (programStatusLabel_)
    {
        programStatusLabel_->setText(
            tr("已更新 %1 属性").arg(robotMotionInstructionTypeLabel(instruction.type)));
    }
}

void RobotArmParamsPanel::notifyProgramChanged()
{
    emit programChanged(program_);
}

Pose6d RobotArmParamsPanel::currentEndEffectorPose() const
{
    if (!arm_)
    {
        return Pose6d{};
    }
    return arm_->endEffectorPose();
}

QString RobotArmParamsPanel::formatInstructionSummary(
    const RobotMotionInstruction& instruction,
    int index) const
{
    const QString typeLabel = robotMotionInstructionTypeLabel(instruction.type);
    if (robotInstructionIsLogic(instruction.type))
    {
        QString detail;
        switch (instruction.type)
        {
        case RobotMotionInstructionType::Wait:
            detail = QStringLiteral("%1 s")
                .arg(instruction.durationMs / 1000.0, 0, 'f', 2);
            break;
        case RobotMotionInstructionType::On:
        case RobotMotionInstructionType::Off:
            detail = instruction.actionSignal.isEmpty()
                ? QStringLiteral("(未指定信号)")
                : instruction.actionSignal;
            break;
        case RobotMotionInstructionType::AttachFrame:
            detail = QStringLiteral("%1 -> %2")
                .arg(instruction.attachFrameId.isEmpty()
                    ? QStringLiteral("frame")
                    : instruction.attachFrameId)
                .arg(instruction.attachParentId.isEmpty()
                    ? QStringLiteral("parent")
                    : instruction.attachParentId);
            break;
        default:
            detail = instructionDescription(instruction.type);
            break;
        }
        QString summary = QStringLiteral("%1. [%2] %3")
            .arg(index + 1)
            .arg(typeLabel)
            .arg(detail);
        if (!instruction.name.isEmpty())
        {
            summary += QStringLiteral("  (%1)").arg(instruction.name);
        }
        return summary;
    }

    const auto formatMm = [](double meters) {
        return QString::number(metersToMillimeters(meters), 'f', 1);
    };
    if (instruction.type == RobotMotionInstructionType::Circular)
    {
        QString summary = QStringLiteral("%1. [%2] 终点  X=%3 Y=%4 Z=%5 mm")
            .arg(index + 1)
            .arg(typeLabel)
            .arg(formatMm(instruction.target.x))
            .arg(formatMm(instruction.target.y))
            .arg(formatMm(instruction.target.z));
        if (!instruction.name.isEmpty())
        {
            summary = instruction.name + QStringLiteral(" — ") + summary;
        }
        return summary;
    }

    QString summary = QStringLiteral("%1. [%2] 终点  X=%3 Y=%4 Z=%5 mm")
        .arg(index + 1)
        .arg(typeLabel)
        .arg(formatMm(instruction.target.x))
        .arg(formatMm(instruction.target.y))
        .arg(formatMm(instruction.target.z));
    if (!instruction.name.isEmpty())
    {
        summary = instruction.name + QStringLiteral(" — ") + summary;
    }
    return summary;
}

QString RobotArmParamsPanel::formatViaSummary(const RobotMotionInstruction& instruction) const
{
    const auto formatMm = [](double meters) {
        return QString::number(metersToMillimeters(meters), 'f', 1);
    };
    return QStringLiteral("Circular 中间点  X=%1 Y=%2 Z=%3 mm")
        .arg(formatMm(instruction.via.x))
        .arg(formatMm(instruction.via.y))
        .arg(formatMm(instruction.via.z));
}

int RobotArmParamsPanel::instructionIndexFromItem(const QTreeWidgetItem* item) const
{
    if (!item)
    {
        return -1;
    }
    const QTreeWidgetItem* root = item->parent() ? item->parent() : item;
    bool ok = false;
    const int index = root->data(0, kRoleInstructionIndex).toInt(&ok);
    return ok ? index : -1;
}

QTreeWidgetItem* RobotArmParamsPanel::findItemBySceneObjectId(const QString& id) const
{
    if (!programTree_ || id.isEmpty())
    {
        return nullptr;
    }

    for (int index = 0; index < programTree_->topLevelItemCount(); ++index)
    {
        QTreeWidgetItem* top = programTree_->topLevelItem(index);
        if (!top)
        {
            continue;
        }
        if (top->data(0, kRoleSceneObjectId).toString() == id)
        {
            return top;
        }
        for (int childIndex = 0; childIndex < top->childCount(); ++childIndex)
        {
            QTreeWidgetItem* child = top->child(childIndex);
            if (child && child->data(0, kRoleSceneObjectId).toString() == id)
            {
                return child;
            }
        }
    }
    return nullptr;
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

    const QSignalBlocker blocker(programTree_);
    programTree_->clear();
    for (int index = 0; index < program_.instructionCount(); ++index)
    {
        const RobotMotionInstruction& instruction = program_.instructions()[index];
        auto* item = new QTreeWidgetItem(programTree_);
        item->setText(0, formatInstructionSummary(instruction, index));
        item->setData(0, kRoleInstructionIndex, index);
        item->setData(
            0,
            kRolePointRole,
            QString::fromLatin1(
                robotInstructionIsLogic(instruction.type) ? kPointRoleLogic : kPointRoleTarget));
        item->setData(0, kRoleSceneObjectId, instruction.sceneObjectId);

        if (instruction.type == RobotMotionInstructionType::Circular &&
            !instruction.viaSceneObjectId.isEmpty())
        {
            auto* viaItem = new QTreeWidgetItem(item);
            viaItem->setText(0, formatViaSummary(instruction));
            viaItem->setData(0, kRoleInstructionIndex, index);
            viaItem->setData(0, kRolePointRole, QString::fromLatin1(kPointRoleVia));
            viaItem->setData(0, kRoleSceneObjectId, instruction.viaSceneObjectId);
            item->setExpanded(true);
        }
    }

    if (!previousId.isEmpty())
    {
        if (QTreeWidgetItem* previous = findItemBySceneObjectId(previousId))
        {
            programTree_->setCurrentItem(previous);
        }
    }
    else if (previousIndex >= 0 && previousIndex < programTree_->topLevelItemCount())
    {
        programTree_->setCurrentItem(programTree_->topLevelItem(previousIndex));
    }

    if (previousIndex >= 0 && previousIndex < program_.instructionCount())
    {
        selectedInstructionIndex_ = previousIndex;
    }
}

void RobotArmParamsPanel::syncProgramToSimulator()
{
    if (programSimulator_)
    {
        programSimulator_->setProgram(program_);
    }
}

void RobotArmParamsPanel::playProgram(const RobotRobotProgram& program)
{
    if (!arm_ || !programSimulator_)
    {
        return;
    }
    if (program.instructionCount() == 0)
    {
        programStatusLabel_->setText(tr("程序为空，请先添加指令"));
        return;
    }
    emit simulationTrajectoryCleared();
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
    // 先把本地程序同步到数据管理器，再请求按「机器人→程序→指令」构建仿真。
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
    refreshFromArm();
    emit armChanged();
}

void RobotArmParamsPanel::onProgramInstructionIndexChanged(int index)
{
    if (!programTree_)
    {
        return;
    }

    for (int row = 0; row < programTree_->topLevelItemCount(); ++row)
    {
        QTreeWidgetItem* item = programTree_->topLevelItem(row);
        if (!item)
        {
            continue;
        }
        QFont font = item->font(0);
        font.setBold(row == index);
        item->setFont(0, font);
        for (int childIndex = 0; childIndex < item->childCount(); ++childIndex)
        {
            if (QTreeWidgetItem* child = item->child(childIndex))
            {
                child->setFont(0, font);
            }
        }
    }

    if (index >= 0 && index < programTree_->topLevelItemCount())
    {
        QTreeWidgetItem* item = programTree_->topLevelItem(index);
        programTree_->setCurrentItem(item);
        if (item)
        {
            programTree_->scrollToItem(item);
        }
    }
}
