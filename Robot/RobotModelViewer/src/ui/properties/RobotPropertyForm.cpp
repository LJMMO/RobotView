#include "ui/properties/RobotPropertyForm.h"

#include "ui/properties/RobotPropertyFormUtils.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>

using namespace RobotPropertyFormUtils;

RobotPropertyForm::RobotPropertyForm(QWidget* parent)
    : QWidget(parent)
{
    grid_ = new QGridLayout(this);
    grid_->setContentsMargins(0, 0, 0, 0);
    grid_->setHorizontalSpacing(10);
    grid_->setVerticalSpacing(10);
}

void RobotPropertyForm::addDoubleField(
    const QString& key,
    const QString& label,
    double min,
    double max,
    int decimals,
    const QString& suffix)
{
    auto* spin = new QDoubleSpinBox(this);
    spin->setRange(min, max);
    spin->setDecimals(decimals);
    if (!suffix.isEmpty())
    {
        spin->setSuffix(suffix);
    }
    grid_->addWidget(createFieldLabel(label, this), row_, 0);
    grid_->addWidget(spin, row_, 1);
    editors_.insert(key, spin);
    connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, key](double value) {
        emit fieldValueChanged(key, value);
    });
    ++row_;
}

void RobotPropertyForm::addIntField(const QString& key, const QString& label, int min, int max)
{
    auto* spin = new QSpinBox(this);
    spin->setRange(min, max);
    grid_->addWidget(createFieldLabel(label, this), row_, 0);
    grid_->addWidget(spin, row_, 1);
    editors_.insert(key, spin);
    connect(spin, QOverload<int>::of(&QSpinBox::valueChanged), this, [this, key](int value) {
        emit fieldValueChanged(key, value);
    });
    ++row_;
}

void RobotPropertyForm::addTextField(const QString& key, const QString& label)
{
    auto* edit = new QLineEdit(this);
    grid_->addWidget(createFieldLabel(label, this), row_, 0);
    grid_->addWidget(edit, row_, 1);
    editors_.insert(key, edit);
    connect(edit, &QLineEdit::textChanged, this, [this, key](const QString& value) {
        emit fieldValueChanged(key, value);
    });
    ++row_;
}

void RobotPropertyForm::addComboField(const QString& key, const QString& label, const QStringList& options)
{
    auto* combo = new QComboBox(this);
    combo->addItems(options);
    grid_->addWidget(createFieldLabel(label, this), row_, 0);
    grid_->addWidget(combo, row_, 1);
    editors_.insert(key, combo);
    connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, key, combo](int) {
        emit fieldValueChanged(key, combo->currentText());
    });
    ++row_;
}

void RobotPropertyForm::addCheckField(const QString& key, const QString& label)
{
    auto* check = new QCheckBox(label, this);
    grid_->addWidget(check, row_, 0, 1, 2);
    editors_.insert(key, check);
    connect(check, &QCheckBox::toggled, this, [this, key](bool value) {
        emit fieldValueChanged(key, value);
    });
    ++row_;
}

QVariant RobotPropertyForm::value(const QString& key) const
{
    QWidget* editor = editors_.value(key);
    if (auto* spin = qobject_cast<QDoubleSpinBox*>(editor))
    {
        return spin->value();
    }
    if (auto* spin = qobject_cast<QSpinBox*>(editor))
    {
        return spin->value();
    }
    if (auto* edit = qobject_cast<QLineEdit*>(editor))
    {
        return edit->text();
    }
    if (auto* combo = qobject_cast<QComboBox*>(editor))
    {
        return combo->currentText();
    }
    if (auto* check = qobject_cast<QCheckBox*>(editor))
    {
        return check->isChecked();
    }
    return {};
}

void RobotPropertyForm::setValue(const QString& key, const QVariant& value)
{
    QWidget* editor = editors_.value(key);
    if (auto* spin = qobject_cast<QDoubleSpinBox*>(editor))
    {
        spin->setValue(value.toDouble());
    }
    else if (auto* spin = qobject_cast<QSpinBox*>(editor))
    {
        spin->setValue(value.toInt());
    }
    else if (auto* edit = qobject_cast<QLineEdit*>(editor))
    {
        edit->setText(value.toString());
    }
    else if (auto* combo = qobject_cast<QComboBox*>(editor))
    {
        combo->setCurrentText(value.toString());
    }
    else if (auto* check = qobject_cast<QCheckBox*>(editor))
    {
        check->setChecked(value.toBool());
    }
}

void RobotPropertyForm::setFieldsEnabled(bool enabled)
{
    for (QWidget* editor : editors_)
    {
        editor->setEnabled(enabled);
    }
}

void RobotPropertyForm::resetAll()
{
    for (auto it = editors_.cbegin(); it != editors_.cend(); ++it)
    {
        setValue(it.key(), {});
    }
}
