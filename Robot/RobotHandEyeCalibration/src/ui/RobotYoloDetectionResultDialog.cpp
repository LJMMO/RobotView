#include "ui/RobotYoloDetectionResultDialog.h"

#include <QAbstractItemView>
#include <QAction>
#include <QColor>
#include <QDialogButtonBox>
#include <QFont>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QItemSelectionModel>
#include <QMenu>
#include <QPushButton>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>

#include <algorithm>

namespace
{
    QTableWidgetItem* makeReadOnlyItem(const QString& text)
    {
        auto* item = new QTableWidgetItem(text);
        item->setFlags(item->flags() & ~Qt::ItemIsEditable);
        return item;
    }
}

RobotYoloDetectionResultDialog::RobotYoloDetectionResultDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("检测结果"));
    resize(760, 420);

    auto* layout = new QVBoxLayout(this);

    resultTable_ = new QTableWidget(0, 5, this);
    resultTable_->setHorizontalHeaderLabels({
        tr("序号"),
        tr("类别"),
        tr("置信度"),
        tr("面积"),
        tr("状态")
    });
    resultTable_->horizontalHeader()->setStretchLastSection(true);
    resultTable_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    resultTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    resultTable_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    resultTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    resultTable_->setAlternatingRowColors(true);
    resultTable_->verticalHeader()->setVisible(false);
    resultTable_->setContextMenuPolicy(Qt::CustomContextMenu);
    layout->addWidget(resultTable_);

    auto* buttonLayout = new QHBoxLayout;
    auto* removeButton = new QPushButton(tr("删除选中"));
    auto* restoreButton = new QPushButton(tr("复原选中"));
    buttonLayout->addStretch();
    buttonLayout->addWidget(removeButton);
    buttonLayout->addWidget(restoreButton);
    layout->addLayout(buttonLayout);

    auto* dialogButtons = new QDialogButtonBox(QDialogButtonBox::Close);
    connect(dialogButtons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(dialogButtons);

    connect(resultTable_, &QTableWidget::customContextMenuRequested, this, &RobotYoloDetectionResultDialog::showContextMenu);
    connect(removeButton, &QPushButton::clicked, this, &RobotYoloDetectionResultDialog::onRemoveSelected);
    connect(restoreButton, &QPushButton::clicked, this, &RobotYoloDetectionResultDialog::onRestoreSelected);
}

void RobotYoloDetectionResultDialog::setDetections(const std::vector<RobotYoloSegDetection>& detections)
{
    setDetectionStates(detections, std::vector<bool>(detections.size(), false));
}

void RobotYoloDetectionResultDialog::setDetectionStates(
    const std::vector<RobotYoloSegDetection>& detections,
    const std::vector<bool>& removedFlags)
{
    items_.clear();
    items_.reserve(detections.size());
    for (size_t index = 0; index < detections.size(); ++index)
    {
        DetectionItem item;
        item.detection = detections[index];
        item.removed = index < removedFlags.size() ? removedFlags[index] : false;
        items_.push_back(std::move(item));
    }
    resultChanged_ = false;
    refreshTable();
}

std::vector<RobotYoloSegDetection> RobotYoloDetectionResultDialog::allDetections() const
{
    std::vector<RobotYoloSegDetection> all;
    all.reserve(items_.size());
    for (const DetectionItem& item : items_)
    {
        all.push_back(item.detection);
    }
    return all;
}

std::vector<bool> RobotYoloDetectionResultDialog::removedFlags() const
{
    std::vector<bool> flags;
    flags.reserve(items_.size());
    for (const DetectionItem& item : items_)
    {
        flags.push_back(item.removed);
    }
    return flags;
}

std::vector<RobotYoloSegDetection> RobotYoloDetectionResultDialog::activeDetections() const
{
    std::vector<RobotYoloSegDetection> active;
    active.reserve(items_.size());
    for (const DetectionItem& item : items_)
    {
        if (!item.removed)
        {
            active.push_back(item.detection);
        }
    }
    return active;
}

int RobotYoloDetectionResultDialog::detectionArea(const RobotYoloSegDetection& detection) const
{
    if (!detection.mask.empty())
    {
        return cv::countNonZero(detection.mask);
    }
    return detection.box.area();
}

void RobotYoloDetectionResultDialog::refreshTable()
{
    if (!resultTable_)
    {
        return;
    }

    resultTable_->clearContents();
    resultTable_->setRowCount(static_cast<int>(items_.size()));

    for (int row = 0; row < static_cast<int>(items_.size()); ++row)
    {
        const DetectionItem& item = items_[static_cast<size_t>(row)];
        const RobotYoloSegDetection& detection = item.detection;

        resultTable_->setItem(row, 0, makeReadOnlyItem(QString::number(row + 1)));
        resultTable_->setItem(row, 1, makeReadOnlyItem(detection.className));
        resultTable_->setItem(
            row,
            2,
            makeReadOnlyItem(QString::number(detection.confidence, 'f', 2)));
        resultTable_->setItem(row, 3, makeReadOnlyItem(QString::number(detectionArea(detection))));
        resultTable_->setItem(
            row,
            4,
            makeReadOnlyItem(item.removed ? tr("已删除") : tr("显示中")));

        const QColor textColor = item.removed ? QColor(160, 160, 160) : QColor(30, 30, 30);
        for (int column = 0; column < resultTable_->columnCount(); ++column)
        {
            if (QTableWidgetItem* tableItem = resultTable_->item(row, column))
            {
                tableItem->setForeground(textColor);
                if (item.removed)
                {
                    QFont font = tableItem->font();
                    font.setStrikeOut(true);
                    tableItem->setFont(font);
                }
            }
        }
    }

    const int activeCount = static_cast<int>(activeDetections().size());
    setWindowTitle(tr("检测结果（显示 %1 / 共 %2）").arg(activeCount).arg(items_.size()));
}

void RobotYoloDetectionResultDialog::setRowsRemoved(const QList<int>& rows, bool removed)
{
    if (rows.isEmpty())
    {
        return;
    }

    bool changed = false;
    for (int row : rows)
    {
        if (row < 0 || row >= static_cast<int>(items_.size()))
        {
            continue;
        }

        DetectionItem& item = items_[static_cast<size_t>(row)];
        if (item.removed != removed)
        {
            item.removed = removed;
            changed = true;
        }
    }

    if (!changed)
    {
        return;
    }

    applyChange();
}

void RobotYoloDetectionResultDialog::applyChange()
{
    resultChanged_ = true;
    refreshTable();
    Q_EMIT detectionsChanged();
}

void RobotYoloDetectionResultDialog::onRemoveSelected()
{
    setRowsRemoved(collectSelectedRows(), true);
}

void RobotYoloDetectionResultDialog::onRestoreSelected()
{
    setRowsRemoved(collectSelectedRows(), false);
}

void RobotYoloDetectionResultDialog::onRemoveAll()
{
    QList<int> rows;
    for (int row = 0; row < static_cast<int>(items_.size()); ++row)
    {
        rows.append(row);
    }
    setRowsRemoved(rows, true);
}

void RobotYoloDetectionResultDialog::onRestoreAll()
{
    QList<int> rows;
    for (int row = 0; row < static_cast<int>(items_.size()); ++row)
    {
        rows.append(row);
    }
    setRowsRemoved(rows, false);
}

void RobotYoloDetectionResultDialog::showContextMenu(const QPoint& position)
{
    const QModelIndex index = resultTable_->indexAt(position);
    if (!index.isValid())
    {
        return;
    }

    const int row = index.row();
    QItemSelectionModel* selection = resultTable_->selectionModel();
    if (!selection->isRowSelected(row, QModelIndex()))
    {
        resultTable_->selectRow(row);
    }

    const auto selectedRows = selection->selectedRows();
    bool hasActive = false;
    bool hasRemoved = false;
    for (const QModelIndex& selected : selectedRows)
    {
        const int selectedRow = selected.row();
        if (selectedRow < 0 || selectedRow >= static_cast<int>(items_.size()))
        {
            continue;
        }

        if (items_[static_cast<size_t>(selectedRow)].removed)
        {
            hasRemoved = true;
        }
        else
        {
            hasActive = true;
        }
    }

    QMenu menu(this);
    if (hasActive)
    {
        QAction* removeAction = menu.addAction(tr("删除选中"));
        connect(removeAction, &QAction::triggered, this, &RobotYoloDetectionResultDialog::onRemoveSelected);
    }
    if (hasRemoved)
    {
        QAction* restoreAction = menu.addAction(tr("复原选中"));
        connect(restoreAction, &QAction::triggered, this, &RobotYoloDetectionResultDialog::onRestoreSelected);
    }

    if (!menu.isEmpty())
    {
        menu.addSeparator();
    }

    QAction* removeAllAction = menu.addAction(tr("全部删除"));
    connect(removeAllAction, &QAction::triggered, this, &RobotYoloDetectionResultDialog::onRemoveAll);

    QAction* restoreAllAction = menu.addAction(tr("全部复原"));
    connect(restoreAllAction, &QAction::triggered, this, &RobotYoloDetectionResultDialog::onRestoreAll);

    menu.exec(resultTable_->viewport()->mapToGlobal(position));
}

QList<int> RobotYoloDetectionResultDialog::collectSelectedRows() const
{
    QList<int> rows;
    if (!resultTable_ || !resultTable_->selectionModel())
    {
        return rows;
    }

    for (const QModelIndex& index : resultTable_->selectionModel()->selectedRows())
    {
        rows.append(index.row());
    }
    return rows;
}
