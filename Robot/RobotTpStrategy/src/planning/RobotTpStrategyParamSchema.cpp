#include "planning/RobotTpStrategyParamSchema.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonObject>
#include <QRegularExpression>
#include <QTextStream>

namespace
{
RobotTpStrategyParamSchema::FieldType parseFieldType(const QString& raw)
{
    if (raw.contains(QStringLiteral("数值")))
    {
        return RobotTpStrategyParamSchema::FieldType::Number;
    }
    if (raw.contains(QStringLiteral("布尔")))
    {
        return RobotTpStrategyParamSchema::FieldType::Boolean;
    }
    if (raw.contains(QStringLiteral("多选")))
    {
        return RobotTpStrategyParamSchema::FieldType::Choice;
    }
    if (raw.contains(QStringLiteral("组合")))
    {
        return RobotTpStrategyParamSchema::FieldType::Group;
    }
    return RobotTpStrategyParamSchema::FieldType::Unknown;
}

QString normalizeKey(const QString& label)
{
    QString key = label;
    key.replace(QStringLiteral("(mm)"), QString());
    key.replace(QStringLiteral("(°)"), QString());
    key.replace(QRegularExpression(QStringLiteral("\\s+")), QStringLiteral("_"));
    return key;
}
} // namespace

QString RobotTpStrategyParamSchema::nodeWidgetDirectory(const QString& resourceRoot)
{
    return QDir(resourceRoot).filePath(QStringLiteral("NodeWidget"));
}

bool RobotTpStrategyParamSchema::loadFromDisplayName(
    const QString& resourceRoot,
    const QString& strategyDisplayName)
{
    fields_.clear();
    const QString path = QDir(nodeWidgetDirectory(resourceRoot)).filePath(strategyDisplayName + QStringLiteral(".csv"));
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        return false;
    }

    QTextStream stream(&file);
    stream.setCodec("UTF-8");
    bool firstLine = true;
    while (!stream.atEnd())
    {
        const QString line = stream.readLine().trimmed();
        if (line.isEmpty())
        {
            continue;
        }

        const QStringList cells = line.split(',', Qt::KeepEmptyParts);
        if (cells.isEmpty())
        {
            continue;
        }

        if (firstLine)
        {
            firstLine = false;
            continue;
        }

        Field field;
        field.label = cells.value(0).trimmed();
        field.key = normalizeKey(field.label);
        field.type = parseFieldType(cells.value(1));
        field.defaultValue = cells.value(2).trimmed();
        field.minValue = cells.value(3).toDouble();
        field.maxValue = cells.value(4).toDouble();
        field.dependency = cells.value(5).trimmed();
        if (field.type == FieldType::Choice)
        {
            for (int index = 3; index < cells.size(); ++index)
            {
                const QString choice = cells.at(index).trimmed();
                if (!choice.isEmpty() && !choice.startsWith(QStringLiteral("依赖项")))
                {
                    field.choices.push_back(choice);
                }
            }
        }
        if (field.type == FieldType::Group || field.key.isEmpty())
        {
            continue;
        }
        fields_.push_back(field);
    }
    return !fields_.empty();
}

QJsonObject RobotTpStrategyParamSchema::defaultParams() const
{
    QJsonObject object;
    for (const Field& field : fields_)
    {
        switch (field.type)
        {
        case FieldType::Number:
            object.insert(field.key, field.defaultValue.toDouble());
            break;
        case FieldType::Boolean:
            object.insert(field.key, field.defaultValue.compare(QStringLiteral("TRUE"), Qt::CaseInsensitive) == 0 ||
                                      field.defaultValue == QStringLiteral("1"));
            break;
        case FieldType::Choice:
            object.insert(field.key, field.defaultValue);
            break;
        default:
            break;
        }
    }
    return object;
}
