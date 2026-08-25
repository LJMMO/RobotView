#ifndef _ROBOTTPSTRATEGY_REGISTRY_H_
#define _ROBOTTPSTRATEGY_REGISTRY_H_
#include "RobotExport.h"

#include "planning/RobotTpStrategyPipeline.h"

#include <QHash>
#include <QString>
#include <functional>
#include <memory>

using RobotTpStrategyCreator = std::function<std::unique_ptr<RobotTpStrategyBase>()>;

/// 策略类自注册表（仿 HPLTPStrategyRegistry）。
class ROBOTTPSTRATEGY_API RobotTpStrategyRegistry
{
public:
    static RobotTpStrategyRegistry& instance();

    void registerStrategy(const QString& className, RobotTpStrategyCreator creator);
    RobotTpStrategyCreator creator(const QString& className) const;
    bool isRegistered(const QString& className) const;

private:
    RobotTpStrategyRegistry() = default;
    QHash<QString, RobotTpStrategyCreator> creators_;
};

/// 在策略 .cpp 末尾调用，自动注册类名 → 工厂函数。
#define REGISTER_ROBOT_TP_STRATEGY(ClassName) \
    namespace \
    { \
    struct ClassName##_Registrar \
    { \
        ClassName##_Registrar() \
        { \
            RobotTpStrategyRegistry::instance().registerStrategy( \
                QStringLiteral(#ClassName), \
                []() -> std::unique_ptr<RobotTpStrategyBase> { return std::make_unique<ClassName>(); }); \
        } \
    }; \
    static ClassName##_Registrar ClassName##_registrar; \
    }

#endif // _ROBOTTPSTRATEGY_REGISTRY_H_
