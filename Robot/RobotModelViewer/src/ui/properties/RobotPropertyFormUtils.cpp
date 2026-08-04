#include "ui/properties/RobotPropertyFormUtils.h"

#include <QDoubleSpinBox>
#include <QLabel>

namespace RobotPropertyFormUtils
{
QLabel* createFieldLabel(const QString& text, QWidget* parent)
{
    auto* label = new QLabel(text, parent);
    label->setStyleSheet(QStringLiteral("color: #5f6368;"));
    return label;
}

QLabel* createValueLabel(QWidget* parent)
{
    auto* label = new QLabel(parent);
    label->setWordWrap(true);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    label->setStyleSheet(QStringLiteral("color: #202124;"));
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
} // namespace RobotPropertyFormUtils
