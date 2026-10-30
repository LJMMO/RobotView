#include "planning/RobotTpStrategyManager.h"

#include "planning/RobotTpStrategyProcessCatalog.h"
#include "planning/RobotTpStrategyRegistry.h"

#include <QDir>
#include <QFile>
#include <QTextStream>

namespace
{
class RobotTpPassThroughProcessingStrategy : public RobotTpStrategyBase
{
public:
    explicit RobotTpPassThroughProcessingStrategy(QString label)
        : label_(std::move(label))
    {
    }

    QString name() const override { return label_; }
    RobotTpStrategyOperationType operationType() const override
    {
        return RobotTpStrategyOperationType::Processing;
    }

    bool process(RobotTpStrategyPlanningContext& context, QString& errorMessage) const override
    {
        Q_UNUSED(context);
        Q_UNUSED(errorMessage);
        return true;
    }

private:
    QString label_;
};
} // namespace

RobotTpStrategyManager& RobotTpStrategyManager::instance()
{
    static RobotTpStrategyManager manager;
    return manager;
}

void RobotTpStrategyManager::reloadFromResourceRoot(const QString& resourceRoot)
{
    resourceRoot_ = resourceRoot;
    loaded_ = false;
    displayToClass_.clear();
    ensureLoaded();
}

void RobotTpStrategyManager::ensureLoaded() const
{
    if (loaded_)
    {
        return;
    }

    loaded_ = true;
    const QString path =
        RobotTpStrategyProcessCatalog::defaultResourceRoot() + QStringLiteral("/StrategyConfig.csv");
    if (!resourceRoot_.isEmpty())
    {
        const QString custom = QDir(resourceRoot_).filePath(QStringLiteral("StrategyConfig.csv"));
        if (QFile::exists(custom))
        {
            // resourceRoot_ reserved for future override
        }
    }

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        return;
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
        if (cells.size() < 2)
        {
            continue;
        }
        if (firstLine)
        {
            firstLine = false;
            continue;
        }

        const QString className = cells.at(0).trimmed();
        const QString displayName = cells.at(1).trimmed();
        if (className.isEmpty() || displayName.isEmpty())
        {
            continue;
        }
        if (RobotTpStrategyRegistry::instance().isRegistered(className))
        {
            displayToClass_.insert(displayName, className);
        }
    }
}

std::unique_ptr<RobotTpStrategyBase> RobotTpStrategyManager::createByDisplayName(
    const QString& displayName) const
{
    ensureLoaded();

    const QString trimmed = displayName.trimmed();
    const QString className = displayToClass_.value(trimmed);
    if (!className.isEmpty())
    {
        const RobotTpStrategyCreator creator = RobotTpStrategyRegistry::instance().creator(className);
        if (creator)
        {
            return creator();
        }
    }

    return std::make_unique<RobotTpPassThroughProcessingStrategy>(trimmed);
}
