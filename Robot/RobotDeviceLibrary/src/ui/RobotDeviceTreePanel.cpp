#include "ui/RobotDeviceTreePanel.h"

#include "app/RobotAppPaths.h"
#include "io/RobotRobotPackageCatalog.h"

#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QIcon>
#include <QLabel>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QScrollArea>
#include <QSizePolicy>
#include <QToolButton>
#include <QVariant>
#include <QVBoxLayout>

namespace
{
    constexpr int kCatalogThumbnailWidth = 112;
    constexpr int kCatalogThumbnailHeight = 96;
    constexpr int kCatalogColumns = 2;

    bool isExampleGroupName(const QString& groupName)
    {
        return groupName.compare(QStringLiteral("示例"), Qt::CaseInsensitive) == 0 ||
               groupName.compare(QStringLiteral("example"), Qt::CaseInsensitive) == 0 ||
               groupName.compare(QStringLiteral("examples"), Qt::CaseInsensitive) == 0 ||
               groupName.compare(QStringLiteral("demo"), Qt::CaseInsensitive) == 0;
    }

    QPixmap makePlaceholderThumbnail(const QString& modelName)
    {
        QPixmap pixmap(kCatalogThumbnailWidth, kCatalogThumbnailHeight);
        pixmap.fill(QColor(235, 238, 242));

        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.setPen(QPen(QColor(180, 186, 194), 1));
        painter.drawRoundedRect(1, 1, pixmap.width() - 2, pixmap.height() - 2, 6, 6);

        painter.setPen(QColor(70, 78, 90));
        QFont font = painter.font();
        font.setPointSize(8);
        font.setBold(true);
        painter.setFont(font);
        const QRect textRect(6, 6, pixmap.width() - 12, pixmap.height() - 12);
        painter.drawText(textRect, Qt::AlignCenter | Qt::TextWordWrap, modelName);
        return pixmap;
    }

    QPixmap loadCatalogThumbnail(const QString& thumbnailPath, const QString& modelName)
    {
        if (!thumbnailPath.isEmpty())
        {
            QPixmap pixmap(thumbnailPath);
            if (!pixmap.isNull())
            {
                return pixmap.scaled(
                    kCatalogThumbnailWidth,
                    kCatalogThumbnailHeight,
                    Qt::KeepAspectRatio,
                    Qt::SmoothTransformation);
            }
        }
        return makePlaceholderThumbnail(modelName);
    }
}

RobotDeviceTreePanel::RobotDeviceTreePanel(QWidget* parent)
    : QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(8);

    hintLabel_ = new QLabel(tr(
        "按品牌文件夹分组显示资源库；点击缩略图导入 URDF。"
        " 也可使用下方按钮选择文件导入。"
        " 已导入设备可在数据管理器「设备库」中右键删除。"));
    hintLabel_->setWordWrap(true);
    layout->addWidget(hintLabel_);

    importUrdfButton_ = new QPushButton(tr("导入 URDF..."));
    importUrdfButton_->setMinimumHeight(36);
    importUrdfButton_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    layout->addWidget(importUrdfButton_);

    catalogScroll_ = new QScrollArea;
    catalogScroll_->setWidgetResizable(true);
    catalogScroll_->setFrameShape(QFrame::NoFrame);
    catalogScroll_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    catalogContent_ = new QWidget;
    catalogLayout_ = new QVBoxLayout(catalogContent_);
    catalogLayout_->setContentsMargins(0, 0, 0, 0);
    catalogLayout_->setSpacing(10);
    catalogScroll_->setWidget(catalogContent_);
    layout->addWidget(catalogScroll_, 1);

    connect(importUrdfButton_, &QPushButton::clicked, this, &RobotDeviceTreePanel::importArmRequested);

    refreshCatalog();
}

void RobotDeviceTreePanel::refreshCatalog()
{
    rebuildCatalogUi();
}

void RobotDeviceTreePanel::rebuildCatalogUi()
{
    if (!catalogLayout_ || !catalogContent_)
    {
        return;
    }

    while (QLayoutItem* item = catalogLayout_->takeAt(0))
    {
        if (QWidget* widget = item->widget())
        {
            widget->deleteLater();
        }
        delete item;
    }

    const std::vector<RobotPackageCatalogGroup> groups =
        RobotRobotPackageCatalog::scan(RobotAppPaths::robotsResourceDir());

    bool hasVisibleGroup = false;
    for (const RobotPackageCatalogGroup& group : groups)
    {
        // 只隐藏「示例」分组（如 Demo 6DOF），保留 FANUC / ABB / INOVANCE 等品牌。
        if (isExampleGroupName(group.name))
        {
            continue;
        }

        auto* groupBox = new QGroupBox(group.name);
        auto* grid = new QGridLayout(groupBox);
        grid->setSpacing(8);

        int column = 0;
        int row = 0;
        for (const RobotPackageCatalogEntry& entry : group.entries)
        {
            QWidget* entryWidget = createCatalogEntryWidget(
                entry.urdfPath,
                entry.thumbnailPath,
                entry.modelName);
            grid->addWidget(entryWidget, row, column);

            ++column;
            if (column >= kCatalogColumns)
            {
                column = 0;
                ++row;
            }
        }

        catalogLayout_->addWidget(groupBox);
        hasVisibleGroup = true;
    }

    if (!hasVisibleGroup)
    {
        auto* emptyLabel = new QLabel(tr("未在 resource/robots 下找到品牌机器人资源包（需含 urdf/ 与 meshes/）。"));
        emptyLabel->setWordWrap(true);
        catalogLayout_->addWidget(emptyLabel);
    }

    catalogLayout_->addStretch();
}

QWidget* RobotDeviceTreePanel::createCatalogEntryWidget(
    const QString& urdfPath,
    const QString& thumbnailPath,
    const QString& modelName)
{
    auto* container = new QWidget;
    auto* entryLayout = new QVBoxLayout(container);
    entryLayout->setContentsMargins(0, 0, 0, 0);
    entryLayout->setSpacing(4);

    auto* button = new QToolButton;
    button->setToolButtonStyle(Qt::ToolButtonIconOnly);
    button->setAutoRaise(true);
    button->setIconSize(QSize(kCatalogThumbnailWidth, kCatalogThumbnailHeight));
    button->setIcon(QIcon(loadCatalogThumbnail(thumbnailPath, modelName)));
    button->setFixedSize(kCatalogThumbnailWidth + 8, kCatalogThumbnailHeight + 8);
    button->setProperty("urdfPath", urdfPath);
    button->setToolTip(tr("导入 %1\n%2").arg(modelName, urdfPath));
    connect(button, &QToolButton::clicked, this, &RobotDeviceTreePanel::onCatalogEntryClicked);

    auto* nameLabel = new QLabel(modelName);
    nameLabel->setAlignment(Qt::AlignHCenter | Qt::AlignTop);
    nameLabel->setWordWrap(true);
    QFont labelFont = nameLabel->font();
    labelFont.setPointSize(8);
    nameLabel->setFont(labelFont);

    entryLayout->addWidget(button, 0, Qt::AlignHCenter);
    entryLayout->addWidget(nameLabel);

    return container;
}

void RobotDeviceTreePanel::onCatalogEntryClicked()
{
    if (auto* button = qobject_cast<QToolButton*>(sender()))
    {
        const QString urdfPath = button->property("urdfPath").toString();
        if (!urdfPath.isEmpty())
        {
            emit catalogImportRequested(urdfPath);
        }
    }
}
