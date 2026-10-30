#include "core/RobotOcctContext.h"

#include <Standard_Version.hxx>

bool RobotOcctContext::initialize()
{
    return true;
}

std::string RobotOcctContext::versionString()
{
    return std::string(OCC_VERSION_STRING_EXT);
}
