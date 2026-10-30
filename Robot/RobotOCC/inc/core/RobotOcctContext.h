#ifndef _ROBOTOCC_CONTEXT_H_
#define _ROBOTOCC_CONTEXT_H_
#include "RobotExport.h"

#include <string>

class ROBOTOCC_API RobotOcctContext
{
public:
    static bool initialize();
    static std::string versionString();
};

#endif // _ROBOTOCC_CONTEXT_H_
