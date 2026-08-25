#include "ui/RobotProgramExportDialog.h"
#include "ui/RobotProgramExportPanel.h"

#include <QDialogButtonBox>
#include <QVBoxLayout>

RobotProgramExportDialog::RobotProgramExportDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("导出程序"));
    setModal(false);
    resize(520, 560);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(8);

    panel_ = new RobotProgramExportPanel(this);
    layout->addWidget(panel_, 1);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Close, this);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(buttonBox);

    connect(panel_, &RobotProgramExportPanel::exportRequested, this, &RobotProgramExportDialog::exportRequested);
}

void RobotProgramExportDialog::setArmContext(
    const QString& armId,
    const QString& armName,
    const RobotArmProgramSet& programSet,
    const RobotArmFrameSet& frameSet)
{
    if (panel_)
    {
        panel_->setArmContext(armId, armName, programSet, frameSet);
    }
}
