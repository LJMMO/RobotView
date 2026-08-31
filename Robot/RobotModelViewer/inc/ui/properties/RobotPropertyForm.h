#ifndef _ROBOTVIEW_PROPERTY_FORM_H_
#define _ROBOTVIEW_PROPERTY_FORM_H_
#include "RobotExport.h"

#include <QHash>
#include <QString>
#include <QVariant>
#include <QWidget>

class QGridLayout;
class QLabel;
class QStringList;
class QVariant;

/// 声明式属性表单：减少 QFormLayout 样板代码。
class ROBOTMODELVIEWER_API RobotPropertyForm : public QWidget
{
    Q_OBJECT

public:
    explicit RobotPropertyForm(QWidget* parent = nullptr);

    void addDoubleField(
        const QString& key,
        const QString& label,
        double min,
        double max,
        int decimals,
        const QString& suffix = QString());
    void addIntField(const QString& key, const QString& label, int min, int max);
    void addTextField(const QString& key, const QString& label);
    void addComboField(const QString& key, const QString& label, const QStringList& options);
    void addCheckField(const QString& key, const QString& label);

    QVariant value(const QString& key) const;
    void setValue(const QString& key, const QVariant& value);
    void setFieldsEnabled(bool enabled);
    void resetAll();

signals:
    void fieldValueChanged(const QString& key, const QVariant& value);

private:
    QGridLayout* grid_ = nullptr;
    int row_ = 0;
    QHash<QString, QWidget*> editors_;
};

#endif
