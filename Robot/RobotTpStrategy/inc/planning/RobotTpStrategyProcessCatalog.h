#ifndef _ROBOTTPSTRATEGY_PROCESS_CATALOG_H_
#define _ROBOTTPSTRATEGY_PROCESS_CATALOG_H_
#include "RobotExport.h"

#include "planning/RobotTpStrategyTypes.h"

#include <QString>
#include <QVector>

/// 从 bin/resource/轨迹策略 加载 CSV 工艺与策略管道。
class ROBOTTPSTRATEGY_API RobotTpStrategyProcessCatalog
{
public:
    struct ProcessEntry
    {
        QString id;
        QString displayName;
        QString flowPath;
    };

    static QString defaultResourceRoot();
    static QString processFlowDirectory(const QString& resourceRoot = defaultResourceRoot());

    explicit RobotTpStrategyProcessCatalog(const QString& resourceRoot = defaultResourceRoot());

    bool reload(QString* errorMessage = nullptr);
    QVector<ProcessEntry> entries() const { return entries_; }
    QString resourceRoot() const { return resourceRoot_; }

    RobotTpStrategyProcessRecipe loadRecipe(const QString& processId, QString* errorMessage = nullptr) const;
    RobotTpStrategyProcessRecipe loadRecipeFromFile(const QString& filePath, QString* errorMessage = nullptr) const;

    /// 写回 ProcessFlow CSV：首行为工艺名+策略节点名；后续 PARAM 行保存各节点参数。
    bool saveRecipe(
        const RobotTpStrategyProcessRecipe& recipe,
        const QString& filePath,
        QString* errorMessage = nullptr) const;

private:
    RobotTpStrategyProcessRecipe parseRecipeFile(
        const QString& filePath,
        const QString& fallbackProcessName,
        QString* errorMessage) const;

    QString resourceRoot_;
    QVector<ProcessEntry> entries_;
};

#endif // _ROBOTTPSTRATEGY_PROCESS_CATALOG_H_
