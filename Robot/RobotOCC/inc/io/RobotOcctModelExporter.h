#ifndef _ROBOTOCC_MODEL_EXPORTER_H_
#define _ROBOTOCC_MODEL_EXPORTER_H_
#include "RobotExport.h"

#include <string>

class TopoDS_Shape;

class ROBOTOCC_API RobotOcctModelExporter
{
public:
    static bool exportStep(const TopoDS_Shape& shape, const std::string& filePath, std::string& errorMessage);
    static bool exportStl(const TopoDS_Shape& shape, const std::string& filePath, std::string& errorMessage);
};

#endif // _ROBOTOCC_MODEL_EXPORTER_H_
