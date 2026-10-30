#include "ui/properties/RobotPropertyFormUtils.h"

#include "ui/RobotAppTheme.h"

#include <QDoubleSpinBox>
#include <QLabel>

namespace RobotPropertyFormUtils
{
namespace
{
QString propertyTextColor()
{
    const RobotAppTheme::ThemeId theme = RobotAppTheme::currentTheme();
    if (theme == RobotAppTheme::ThemeId::Black)
    {
        return QStringLiteral("#ffffff");
    }
    return RobotAppTheme::colorsFor(theme).primaryText;
}

void stylePropertyLabel(QLabel* label)
{
    if (!label)
    {
        return;
    }
    const QString color = propertyTextColor();
    if (label->property("propertyTitle").toBool())
    {
        label->setStyleSheet(QStringLiteral(
            "font-size: 15px; font-weight: 600; color: %1; background: transparent;")
            .arg(color));
        return;
    }
    label->setStyleSheet(QStringLiteral("color: %1; background: transparent;").arg(color));
}
} // namespace

QLabel* createFieldLabel(const QString& text, QWidget* parent)
{
    auto* label = new QLabel(text, parent);
    stylePropertyLabel(label);
    return label;
}

QLabel* createValueLabel(QWidget* parent)
{
    auto* label = new QLabel(parent);
    label->setWordWrap(true);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    stylePropertyLabel(label);
    return label;
}

QDoubleSpinBox* createPositionSpin(QWidget* parent)
{
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(-100000.0, 100000.0);
    spin->setDecimals(3);
    spin->setSingleStep(0.1);
    spin->setKeyboardTracking(false);
    return spin;
}

QDoubleSpinBox* createRotationSpin(QWidget* parent)
{
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(-360.0, 360.0);
    spin->setDecimals(3);
    spin->setSingleStep(1.0);
    spin->setKeyboardTracking(false);
    spin->setWrapping(true);
    return spin;
}

void setFieldValue(QLabel* valueLabel, const QString& text)
{
    if (valueLabel)
    {
        valueLabel->setText(text);
    }
}

void setCountFieldValue(QLabel* valueLabel, int count)
{
    if (!valueLabel)
    {
        return;
    }
    valueLabel->setText(count >= 0 ? QString::number(count) : QObject::tr("—"));
}

void applyPropertyTextColors(QWidget* root)
{
    if (!root)
    {
        return;
    }
    if (auto* label = qobject_cast<QLabel*>(root))
    {
        stylePropertyLabel(label);
    }
    const auto labels = root->findChildren<QLabel*>();
    for (QLabel* label : labels)
    {
        stylePropertyLabel(label);
    }
}
} // namespace RobotPropertyFormUtils
