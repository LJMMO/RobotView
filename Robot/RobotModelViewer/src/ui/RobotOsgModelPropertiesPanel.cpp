#include "ui/RobotOsgModelPropertiesPanel.h"

#include "ui/RobotAppTheme.h"
#include "ui/RobotPropertyPageIds.h"
#include "ui/properties/RobotPropertyFormUtils.h"
#include "ui/properties/RobotPropertyPage.h"
#include "ui/properties/RobotPropertyPageRegistry.h"

#include <QDebug>
#include <QLabel>
#include <QStackedWidget>
#include <QVBoxLayout>

RobotOsgModelPropertiesPanel::RobotOsgModelPropertiesPanel(QWidget* parent)
    : QWidget(parent)
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(12, 12, 12, 12);
    rootLayout->setSpacing(10);

    titleLabel_ = new QLabel(tr("属性"), this);
    titleLabel_->setProperty("propertyTitle", true);
    rootLayout->addWidget(titleLabel_);

    pageStack_ = new QStackedWidget(this);
    rootLayout->addWidget(pageStack_, 1);

    ensurePage(RobotPropertyPageIds::Empty);
    clearSelection();
    applyTheme();
}

void RobotOsgModelPropertiesPanel::applyTheme()
{
    const RobotAppTheme::ThemeColors colors = RobotAppTheme::colorsFor(RobotAppTheme::currentTheme());
    const QString textColor = RobotAppTheme::currentTheme() == RobotAppTheme::ThemeId::Black
        ? QStringLiteral("#ffffff")
        : colors.primaryText;
    setStyleSheet(QStringLiteral(
        "QLabel, QCheckBox, QRadioButton, QGroupBox, QGroupBox::title,"
        "QDoubleSpinBox, QSpinBox, QLineEdit, QComboBox {"
        "  color: %1;"
        "  background: transparent;"
        "}"
        "QDoubleSpinBox, QSpinBox, QLineEdit, QComboBox {"
        "  background: %2;"
        "}")
        .arg(textColor, colors.inputBackground));
    RobotPropertyFormUtils::applyPropertyTextColors(this);
}

void RobotOsgModelPropertiesPanel::applyPropertyMutation(const RobotPropertyPayload& payload)
{
    if (payload.isNull())
    {
        return;
    }

    auto* page = pageForId(payload.pageId());
    if (!page)
    {
        page = ensurePage(payload.pageId());
    }
    if (!page)
    {
        return;
    }

    page->refresh(payload);
    page->setBaselinePayload(payload);
    activatePage(page);
}

RobotPropertyPage* RobotOsgModelPropertiesPanel::pageForId(const QString& pageId) const
{
    return pageCache_.value(pageId, nullptr);
}

RobotPropertyPage* RobotOsgModelPropertiesPanel::ensurePage(const QString& pageId)
{
    const auto cached = pageCache_.constFind(pageId);
    if (cached != pageCache_.constEnd())
    {
        return cached.value();
    }

    auto* page = RobotPropertyPageRegistry::instance().create(pageId, pageStack_);
    if (!page)
    {
        qWarning() << "[PropertyPanel] unregistered page id:" << pageId;
        return nullptr;
    }

    pageStack_->addWidget(page);
    RobotPropertyFormUtils::applyPropertyTextColors(page);
    connect(page, &RobotPropertyPage::previewChanged, this, &RobotOsgModelPropertiesPanel::propertyPreviewChanged);
    connect(page, &RobotPropertyPage::committed, this, &RobotOsgModelPropertiesPanel::propertyCommitted);
    pageCache_.insert(pageId, page);
    return page;
}

void RobotOsgModelPropertiesPanel::showSelection(const RobotPropertyPayload& payload)
{
    if (payload.isNull())
    {
        clearSelection();
        return;
    }

    auto* page = ensurePage(payload.pageId());
    if (!page)
    {
        clearSelection();
        return;
    }

    if (!page->load(payload))
    {
        qWarning() << "[PropertyPanel] page rejected payload:" << payload.pageId();
        clearSelection();
        return;
    }
    page->setBaselinePayload(payload);
    activatePage(page);
}

void RobotOsgModelPropertiesPanel::updateSelection(const RobotPropertyPayload& payload)
{
    auto* current = qobject_cast<RobotPropertyPage*>(pageStack_->currentWidget());
    if (!current || current->pageId() != payload.pageId())
    {
        return;
    }
    current->refresh(payload);
}

void RobotOsgModelPropertiesPanel::clearSelection()
{
    for (auto* page : pageCache_)
    {
        if (page)
        {
            page->clear();
            page->setBaselinePayload(RobotPropertyPayload());
        }
    }
    if (auto* emptyPage = pageCache_.value(RobotPropertyPageIds::Empty))
    {
        activatePage(emptyPage);
    }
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
