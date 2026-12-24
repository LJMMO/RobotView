#include "ui/RobotDepthColorAlignPanelWidget.h"

#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QVBoxLayout>

namespace
{
QDoubleSpinBox* makeSpin(QWidget* parent, double minimum, double maximum, double step, int decimals, double value)
{
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(minimum, maximum);
    spin->setSingleStep(step);
    spin->setDecimals(decimals);
    spin->setValue(value);
    spin->setKeyboardTracking(false);
    return spin;
}

void addIntrinsicRows(
    QFormLayout* form,
    QWidget* parent,
    const RobotCameraIntrinsics& intrinsics,
    QDoubleSpinBox*& fx,
    QDoubleSpinBox*& fy,
    QDoubleSpinBox*& cx,
    QDoubleSpinBox*& cy,
    QDoubleSpinBox*& k1,
    QDoubleSpinBox*& k2,
    QDoubleSpinBox*& p1,
    QDoubleSpinBox*& p2)
{
    fx = makeSpin(parent, 1.0, 20000.0, 1.0, 4, intrinsics.fx);
    fy = makeSpin(parent, 1.0, 20000.0, 1.0, 4, intrinsics.fy);
    cx = makeSpin(parent, -2000.0, 20000.0, 1.0, 4, intrinsics.cx);
    cy = makeSpin(parent, -2000.0, 20000.0, 1.0, 4, intrinsics.cy);
    k1 = makeSpin(parent, -5.0, 5.0, 0.001, 6, intrinsics.k1);
    k2 = makeSpin(parent, -5.0, 5.0, 0.001, 6, intrinsics.k2);
    p1 = makeSpin(parent, -5.0, 5.0, 0.001, 6, intrinsics.p1);
    p2 = makeSpin(parent, -5.0, 5.0, 0.001, 6, intrinsics.p2);
    form->addRow(QObject::tr("fx"), fx);
    form->addRow(QObject::tr("fy"), fy);
    form->addRow(QObject::tr("cx"), cx);
    form->addRow(QObject::tr("cy"), cy);
    form->addRow(QObject::tr("k1"), k1);
    form->addRow(QObject::tr("k2"), k2);
    form->addRow(QObject::tr("p1"), p1);
    form->addRow(QObject::tr("p2"), p2);
}

RobotCameraIntrinsics readIntrinsics(
    QDoubleSpinBox* fx,
    QDoubleSpinBox* fy,
    QDoubleSpinBox* cx,
    QDoubleSpinBox* cy,
    QDoubleSpinBox* k1,
    QDoubleSpinBox* k2,
    QDoubleSpinBox* p1,
    QDoubleSpinBox* p2)
{
    RobotCameraIntrinsics intrinsics;
    intrinsics.fx = fx->value();
    intrinsics.fy = fy->value();
    intrinsics.cx = cx->value();
    intrinsics.cy = cy->value();
    intrinsics.k1 = k1->value();
    intrinsics.k2 = k2->value();
    intrinsics.p1 = p1->value();
    intrinsics.p2 = p2->value();
    return intrinsics;
}
}

RobotDepthColorAlignPanelWidget::RobotDepthColorAlignPanelWidget(QWidget* parent)
    : QWidget(parent)
{
    setupUi();
}

void RobotDepthColorAlignPanelWidget::setupUi()
{
    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto* page = new QWidget(scroll);
    auto* root = new QVBoxLayout(page);
    root->setContentsMargins(8, 8, 8, 8);
    root->setSpacing(6);
    scroll->setWidget(page);
    outer->addWidget(scroll);
    setMinimumHeight(160);

    auto* hint = new QLabel(tr(
        "1. 填写参数  2. 加载成对图像  3. 在深度图上圈选标定板  4. 求解并对齐"));
    hint->setWordWrap(true);
    root->addWidget(hint);

    auto* parameterButton = new QPushButton(tr("填写参数"));
    parameterSummaryLabel_ = new QLabel;
    parameterSummaryLabel_->setWordWrap(true);
    root->addWidget(parameterButton);
    root->addWidget(parameterSummaryLabel_);

    auto* loadRow = new QHBoxLayout;
    auto* folderButton = new QPushButton(tr("加载姿态文件夹"));
    auto* pairButton = new QPushButton(tr("添加一组"));
    loadRow->addWidget(folderButton);
    loadRow->addWidget(pairButton);
    root->addLayout(loadRow);

    poseList_ = new QListWidget;
    poseList_->setMinimumHeight(90);
    root->addWidget(poseList_);

    auto* recircleButton = new QPushButton(tr("重新圈选当前组"));
    auto* solveButton = new QPushButton(tr("求解并对齐"));
    showResultButton_ = new QPushButton(tr("查看对齐结果"));
    showResultButton_->setCheckable(true);
    auto* exportButton = new QPushButton(tr("导出对齐深度"));
    root->addWidget(recircleButton);
    root->addWidget(solveButton);
    root->addWidget(showResultButton_);
    root->addWidget(exportButton);

    resultLabel_ = new QLabel(tr("尚未求解外参"));
    resultLabel_->setWordWrap(true);
    root->addWidget(resultLabel_);
    statusLabel_ = new QLabel(tr("加载图像后，在深度图上左键加点，右键闭合。"));
    statusLabel_->setWordWrap(true);
    root->addWidget(statusLabel_);
    root->addStretch(1);

    connect(parameterButton, &QPushButton::clicked, this, &RobotDepthColorAlignPanelWidget::editParameters);
    connect(folderButton, &QPushButton::clicked, this, &RobotDepthColorAlignPanelWidget::loadFolderRequested);
    connect(pairButton, &QPushButton::clicked, this, &RobotDepthColorAlignPanelWidget::addPairRequested);
    connect(recircleButton, &QPushButton::clicked, this, &RobotDepthColorAlignPanelWidget::recircleRequested);
    connect(solveButton, &QPushButton::clicked, this, &RobotDepthColorAlignPanelWidget::solveAndAlignRequested);
    connect(showResultButton_, &QPushButton::clicked, this, &RobotDepthColorAlignPanelWidget::showAlignResultRequested);
    connect(exportButton, &QPushButton::clicked, this, &RobotDepthColorAlignPanelWidget::exportAlignedRequested);
    connect(poseList_, &QListWidget::currentRowChanged, this, &RobotDepthColorAlignPanelWidget::poseSelected);

    depthIntrinsics_ = colorIntrinsics_;
    refreshParameterSummary();
}

void RobotDepthColorAlignPanelWidget::refreshParameterSummary()
{
    if (!parameterSummaryLabel_)
    {
        return;
    }
    const QString depthText = depthSameAsColor_
        ? tr("深度内参与彩色相同")
        : tr("深度 fx %1  fy %2").arg(depthIntrinsics_.fx, 0, 'f', 1).arg(depthIntrinsics_.fy, 0, 'f', 1);
    parameterSummaryLabel_->setText(
        tr("彩色 fx %1  fy %2  cx %3  cy %4\n%5  毫米比例 %6\n标定板 %7 x %8  边长 %9 mm")
            .arg(colorIntrinsics_.fx, 0, 'f', 1)
            .arg(colorIntrinsics_.fy, 0, 'f', 1)
            .arg(colorIntrinsics_.cx, 0, 'f', 1)
            .arg(colorIntrinsics_.cy, 0, 'f', 1)
            .arg(depthText)
            .arg(depthMmScale_, 0, 'g', 6)
            .arg(board_.cols)
            .arg(board_.rows)
            .arg(board_.squareSizeMm, 0, 'f', 2));
}

void RobotDepthColorAlignPanelWidget::editParameters()
{
    QDialog dialog(this);
    dialog.setWindowTitle(tr("填写深度对齐参数"));
    dialog.resize(420, 560);

    auto* layout = new QVBoxLayout(&dialog);
    auto* scroll = new QScrollArea(&dialog);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto* page = new QWidget(scroll);
    auto* pageLayout = new QVBoxLayout(page);

    auto* colorGroup = new QGroupBox(tr("彩色内参"), page);
    auto* colorForm = new QFormLayout(colorGroup);
    QDoubleSpinBox *cfx = nullptr, *cfy = nullptr, *ccx = nullptr, *ccy = nullptr;
    QDoubleSpinBox *ck1 = nullptr, *ck2 = nullptr, *cp1 = nullptr, *cp2 = nullptr;
    addIntrinsicRows(colorForm, colorGroup, colorIntrinsics_, cfx, cfy, ccx, ccy, ck1, ck2, cp1, cp2);
    pageLayout->addWidget(colorGroup);

    auto* depthGroup = new QGroupBox(tr("深度内参"), page);
    auto* depthLayout = new QVBoxLayout(depthGroup);
    auto* sameCheck = new QCheckBox(tr("深度内参与畸变与彩色相同"), depthGroup);
    sameCheck->setChecked(depthSameAsColor_);
    depthLayout->addWidget(sameCheck);
    auto* depthForm = new QFormLayout;
    QDoubleSpinBox *dfx = nullptr, *dfy = nullptr, *dcx = nullptr, *dcy = nullptr;
    QDoubleSpinBox *dk1 = nullptr, *dk2 = nullptr, *dp1 = nullptr, *dp2 = nullptr;
    addIntrinsicRows(depthForm, depthGroup, depthIntrinsics(), dfx, dfy, dcx, dcy, dk1, dk2, dp1, dp2);
    auto* scaleSpin = makeSpin(depthGroup, 0.000001, 10000.0, 0.1, 6, depthMmScale_);
    depthForm->addRow(tr("毫米比例"), scaleSpin);
    depthLayout->addLayout(depthForm);
    pageLayout->addWidget(depthGroup);

    auto* boardGroup = new QGroupBox(tr("标定板"), page);
    auto* boardForm = new QFormLayout(boardGroup);
    auto* colsSpin = new QSpinBox(boardGroup);
    auto* rowsSpin = new QSpinBox(boardGroup);
    colsSpin->setRange(3, 31);
    rowsSpin->setRange(3, 31);
    colsSpin->setValue(board_.cols);
    rowsSpin->setValue(board_.rows);
    auto* squareSpin = makeSpin(boardGroup, 0.1, 500.0, 0.5, 3, board_.squareSizeMm);
    boardForm->addRow(tr("列"), colsSpin);
    boardForm->addRow(tr("行"), rowsSpin);
    boardForm->addRow(tr("方格边长 mm"), squareSpin);
    pageLayout->addWidget(boardGroup);
    pageLayout->addStretch(1);
    scroll->setWidget(page);
    layout->addWidget(scroll);

    const QList<QDoubleSpinBox*> depthSpins{dfx, dfy, dcx, dcy, dk1, dk2, dp1, dp2};
    auto applySame = [&]() {
        const bool same = sameCheck->isChecked();
        for (QDoubleSpinBox* spin : depthSpins)
        {
            spin->setEnabled(!same);
        }
        if (!same)
        {
            return;
        }
        dfx->setValue(cfx->value());
        dfy->setValue(cfy->value());
        dcx->setValue(ccx->value());
        dcy->setValue(ccy->value());
        dk1->setValue(ck1->value());
        dk2->setValue(ck2->value());
        dp1->setValue(cp1->value());
        dp2->setValue(cp2->value());
    };
    connect(sameCheck, &QCheckBox::toggled, &dialog, [&](bool) { applySame(); });
    applySame();

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted)
    {
        return;
    }

    colorIntrinsics_ = readIntrinsics(cfx, cfy, ccx, ccy, ck1, ck2, cp1, cp2);
    depthSameAsColor_ = sameCheck->isChecked();
    depthIntrinsics_ = depthSameAsColor_
        ? colorIntrinsics_
        : readIntrinsics(dfx, dfy, dcx, dcy, dk1, dk2, dp1, dp2);
    depthMmScale_ = scaleSpin->value();
    board_.cols = colsSpin->value();
    board_.rows = rowsSpin->value();
    board_.squareSizeMm = squareSpin->value();
    refreshParameterSummary();
    Q_EMIT parametersChanged();
}

RobotCameraIntrinsics RobotDepthColorAlignPanelWidget::colorIntrinsics() const
{
    return colorIntrinsics_;
}

RobotCameraIntrinsics RobotDepthColorAlignPanelWidget::depthIntrinsics() const
{
    return depthSameAsColor_ ? colorIntrinsics_ : depthIntrinsics_;
}

bool RobotDepthColorAlignPanelWidget::depthSameAsColor() const
{
    return depthSameAsColor_;
}

BoardParams RobotDepthColorAlignPanelWidget::boardParams() const
{
    return board_;
}

double RobotDepthColorAlignPanelWidget::depthMmScale() const
{
    return depthMmScale_;
}

void RobotDepthColorAlignPanelWidget::setColorIntrinsics(const RobotCameraIntrinsics& intrinsics)
{
    colorIntrinsics_ = intrinsics;
    if (depthSameAsColor_)
    {
        depthIntrinsics_ = colorIntrinsics_;
    }
    refreshParameterSummary();
}

void RobotDepthColorAlignPanelWidget::setDepthIntrinsics(const RobotCameraIntrinsics& intrinsics, bool sameAsColor)
{
    depthSameAsColor_ = sameAsColor;
    depthIntrinsics_ = sameAsColor ? colorIntrinsics_ : intrinsics;
    refreshParameterSummary();
}

void RobotDepthColorAlignPanelWidget::setBoardParams(const BoardParams& board)
{
    board_ = board;
    refreshParameterSummary();
}

void RobotDepthColorAlignPanelWidget::setDepthMmScale(double scale)
{
    depthMmScale_ = scale;
    refreshParameterSummary();
}

void RobotDepthColorAlignPanelWidget::setPoseRows(const QStringList& rows, int currentIndex)
{
    const bool blocked = poseList_->blockSignals(true);
    poseList_->clear();
    poseList_->addItems(rows);
    if (currentIndex >= 0 && currentIndex < rows.size())
    {
        poseList_->setCurrentRow(currentIndex);
    }
    poseList_->blockSignals(blocked);
}

void RobotDepthColorAlignPanelWidget::setResultText(const QString& text)
{
    resultLabel_->setText(text);
}

void RobotDepthColorAlignPanelWidget::setStatusText(const QString& text)
{
    statusLabel_->setText(text);
}

void RobotDepthColorAlignPanelWidget::setAlignResultVisible(bool visible)
{
    if (showResultButton_)
    {
        showResultButton_->setChecked(visible);
    }
}
