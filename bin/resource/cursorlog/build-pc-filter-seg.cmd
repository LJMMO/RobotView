@echo off
setlocal
set "MSB=D:\Program Files (x86)\Microsoft Visual Studio\2019\Community\MSBuild\Current\Bin\MSBuild.exe"
mkdir "E:\Robot\bin\resource\cursorlog" 2>nul
echo Building filter/segment... > "E:\Robot\bin\resource\cursorlog\build-pc-filter-seg.log"
"%MSB%" "E:\Robot\Robot\RobotPcl\RobotPcl.vcxproj" /p:Configuration=Debug /p:Platform=x64 /m:1 /v:minimal /nologo /t:Build >> "E:\Robot\bin\resource\cursorlog\build-pc-filter-seg.log" 2>&1
if errorlevel 1 goto fail
"%MSB%" "E:\Robot\Robot\RobotPointCloudProcessing\RobotPointCloudProcessing.vcxproj" /p:Configuration=Debug /p:Platform=x64 /m:1 /v:minimal /nologo /t:Build >> "E:\Robot\bin\resource\cursorlog\build-pc-filter-seg.log" 2>&1
if errorlevel 1 goto fail
"%MSB%" "E:\Robot\Robot\RobotView\RobotView.vcxproj" /p:Configuration=Debug /p:Platform=x64 /m:1 /v:minimal /nologo /t:Build >> "E:\Robot\bin\resource\cursorlog\build-pc-filter-seg.log" 2>&1
echo DONE:%ERRORLEVEL% >> "E:\Robot\bin\resource\cursorlog\build-pc-filter-seg.log"
exit /b %ERRORLEVEL%
:fail
echo FAIL:%ERRORLEVEL% >> "E:\Robot\bin\resource\cursorlog\build-pc-filter-seg.log"
exit /b %ERRORLEVEL%
