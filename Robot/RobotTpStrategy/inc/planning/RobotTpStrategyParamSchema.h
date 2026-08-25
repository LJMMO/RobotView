#ifndef _ROBOTTPSTRATEGY_PARAM_SCHEMA_H_
#define _ROBOTTPSTRATEGY_PARAM_SCHEMA_H_
#include "RobotExport.h"

#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <QVector>

/// NodeWidget CSV 参数 schema。
class ROBOTTPSTRATEGY_API RobotTpStrategyParamSchema
{
public:
    enum class FieldType
    {
        Group,
        Number,
        Boolean,
        Choice,
        Unknown
    };

    struct Field
    {
        QString key;
        QString label;
        FieldType type = FieldType::Unknown;
        QString defaultValue;
        double minValue = 0.0;
        double maxValue = 0.0;
        QStringList choices;
        QString dependency;
    };

    static QString nodeWidgetDirectory(const QString& resourceRoot);

    bool loadFromDisplayName(const QString& resourceRoot, const QString& strategyDisplayName);

    const QVector<Field>& fields() const { return fields_; }
    QJsonObject defaultParams() const;

private:
    QVector<Field> fields_;
};

#endif // _ROBOTTPSTRATEGY_PARAM_SCHEMA_H_
