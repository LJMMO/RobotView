#ifndef _ROBOTVIEW_APP_PATHS_H_
#define _ROBOTVIEW_APP_PATHS_H_
#include "RobotExport.h"

#include <QString>

namespace RobotAppPaths
{
QString ROBOTBACKEND_API textureLibraryDir();
QString ROBOTBACKEND_API yoloResourceDir();
QString ROBOTBACKEND_API yoloTestResourceDir();
QString ROBOTBACKEND_API defaultYoloRgbImagePath();
QString ROBOTBACKEND_API defaultYoloDepthImagePath();
QString ROBOTBACKEND_API yoloOnnxBrowseDirectory();
QString ROBOTBACKEND_API findDefaultYoloOnnxFile();
QString ROBOTBACKEND_API yoloSegModelPath();
QString ROBOTBACKEND_API yoloDatasetYamlPath();
QString ROBOTBACKEND_API robotsResourceDir();
QString ROBOTBACKEND_API cadModelImportDir();
QString ROBOTBACKEND_API defaultDemoSixAxisUrdfPath();
QString ROBOTBACKEND_API programExportResourceDir();
QString ROBOTBACKEND_API postProcessorsResourceDir();
QString ROBOTBACKEND_API programExportRunnerScriptPath();
QString ROBOTBACKEND_API programExportTempDir();
QString ROBOTBACKEND_API programExportManifestPath();
QString ROBOTBACKEND_API bundledPythonDir();
QString ROBOTBACKEND_API bundledPythonExecutablePath();
QString ROBOTBACKEND_API bundledCommGatewayDir();
QString ROBOTBACKEND_API bundledCommGatewayExecutablePath();
}

#endif // _ROBOTVIEW_APP_PATHS_H_
