#include "core/RobotRobWorkRuntime.h"

#include <exception>

#if defined(ROBOT_HAS_ROBWORK)
#  include <RobWorkConfig.hpp>
#  include <rw/math/Q.hpp>
#endif

bool robotRobWorkIsAvailable()
{
#if defined(ROBOT_HAS_ROBWORK)
    return true;
#else
    return false;
#endif
}

QString robotRobWorkVersion()
{
#if defined(ROBOT_HAS_ROBWORK)
    return QString::fromLatin1(RW_VERSION);
#else
    return QString();
#endif
}

QString robotRobWorkRevision()
{
#if defined(ROBOT_HAS_ROBWORK)
    return QString::fromLatin1(RW_REVISION);
#else
    return QString();
#endif
}

bool robotRobWorkSmokeTest(QString* errorMessage)
{
#if defined(ROBOT_HAS_ROBWORK)
    try
    {
        rw::math::Q q(6, 0.0);
        if (q.size() != 6)
        {
            if (errorMessage)
            {
                *errorMessage = QStringLiteral("RobWork Q size mismatch");
            }
            return false;
        }
        return true;
    }
    catch (const std::exception& ex)
    {
        if (errorMessage)
        {
            *errorMessage = QString::fromLocal8Bit(ex.what());
        }
        return false;
    }
#else
    if (errorMessage)
    {
        *errorMessage = QStringLiteral("RobWork SDK not linked (ROBOT_HAS_ROBWORK undefined)");
    }
    return false;
#endif
}
