#include "ui/RobotCalibrationSampleListDialog.h"

#include <QAbstractItemView>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QMessageBox>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>

RobotCalibrationSampleListDialog::RobotCalibrationSampleListDialog(RobotCalibrationSession* session, QWidget* parent)
    : QDialog(parent)
    , session_(session)
{
    setWindowTitle(tr("标定样本列表"));
    resize(920, 480);

    auto* layout = new QVBoxLayout(this);

    sampleTable_ = new QTableWidget(0, 12, this);
    sampleTable_->setHorizontalHeaderLabels({
        tr("序号"), tr("类型"), tr("图像"),
        tr("X"), tr("Y"), tr("Z"), tr("Rx"), tr("Ry"), tr("Rz"),
        tr("角点"), tr("重投影误差"), tr("状态")
    });
    sampleTable_->horizontalHeader()->setStretchLastSection(true);
    sampleTable_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
    sampleTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    sampleTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    sampleTable_->setAlternatingRowColors(true);
    sampleTable_->verticalHeader()->setVisible(false);
    layout->addWidget(sampleTable_);

    auto* buttonLayout = new QHBoxLayout;
    auto* removeButton = new QPushButton(tr("删除选中"));
    auto* clearButton = new QPushButton(tr("清空全部"));
    buttonLayout->addStretch();
    buttonLayout->addWidget(removeButton);
    buttonLayout->addWidget(clearButton);
    layout->addLayout(buttonLayout);

    auto* dialogButtons = new QDialogButtonBox(QDialogButtonBox::Close);
    connect(dialogButtons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(dialogButtons);

    connect(removeButton, &QPushButton::clicked, this, &RobotCalibrationSampleListDialog::onRemoveSelected);
    connect(clearButton, &QPushButton::clicked, this, &RobotCalibrationSampleListDialog::onClearAll);

    refreshTable();
}

bool RobotCalibrationSampleListDialog::samplesChanged() const
{
    return samplesChanged_;
}

void RobotCalibrationSampleListDialog::refreshTable()
{
    if (!session_ || !sampleTable_)
    {
        return;
    }

    sampleTable_->clearContents();
    const auto& samples = session_->samples();
    sampleTable_->setRowCount(static_cast<int>(samples.size()));
    for (int row = 0; row < static_cast<int>(samples.size()); ++row)
    {
        const auto& sample = samples[row];
        sampleTable_->setItem(row, 0, new QTableWidgetItem(QString::number(sample.id)));
        sampleTable_->setItem(row, 1, new QTableWidgetItem(calibrationTypeToString(sample.type)));
        sampleTable_->setItem(row, 2, new QTableWidgetItem(sample.imagePath));
        sampleTable_->setItem(row, 3, new QTableWidgetItem(QString::number(sample.robotPose.x, 'f', 2)));
        sampleTable_->setItem(row, 4, new QTableWidgetItem(QString::number(sample.robotPose.y, 'f', 2)));
        sampleTable_->setItem(row, 5, new QTableWidgetItem(QString::number(sample.robotPose.z, 'f', 2)));
        sampleTable_->setItem(row, 6, new QTableWidgetItem(QString::number(sample.robotPose.rx, 'f', 3)));
        sampleTable_->setItem(row, 7, new QTableWidgetItem(QString::number(sample.robotPose.ry, 'f', 3)));
        sampleTable_->setItem(row, 8, new QTableWidgetItem(QString::number(sample.robotPose.rz, 'f', 3)));
        sampleTable_->setItem(row, 9, new QTableWidgetItem(QString::number(sample.corners.size())));
        sampleTable_->setItem(row, 10, new QTableWidgetItem(QString::number(sample.reprojectionError, 'f', 3)));
        sampleTable_->setItem(row, 11, new QTableWidgetItem(sample.status));
    }
}

void RobotCalibrationSampleListDialog::onRemoveSelected()
{
    if (!session_ || !sampleTable_)
    {
        return;
    }

    const auto selected = sampleTable_->selectionModel()->selectedRows();
    if (selected.isEmpty())
    {
        return;
    }

    QList<int> rows;
    for (const auto& index : selected)
    {
        rows.append(index.row());
    }
    std::sort(rows.begin(), rows.end(), std::greater<int>());
    for (int row : rows)
    {
        session_->removeSample(row);
    }

    samplesChanged_ = true;
    refreshTable();
}

void RobotCalibrationSampleListDialog::onClearAll()
{
    if (!session_ || session_->samples().empty())
    {
        return;
    }

    if (QMessageBox::question(this, tr("确认清空"), tr("确定清空全部样本吗？")) != QMessageBox::Yes)
    {
        return;
    }

    session_->clearSamples();
    samplesChanged_ = true;
    refreshTable();
}
