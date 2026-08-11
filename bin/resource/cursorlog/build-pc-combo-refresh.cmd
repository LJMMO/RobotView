@echo off
setlocal
set "MSB=D:\Program Files (x86)\Microsoft Visual Studio\2019\Community\MSBuild\Current\Bin\MSBuild.exe"
mkdir "E:\Robot\bin\resource\cursorlog" 2>nul
"%MSB%" "E:\Robot\Robot\RobotPointCloudProcessing\RobotPointCloudProcessing.vcxproj" /p:Configuration=Debug /p:Platform=x64 /m:1 /v:minimal /nologo /t:Build > "E:\Robot\bin\resource\cursorlog\build-pc-combo-refresh.log" 2>&1
echo DONE:%ERRORLEVEL% >> "E:\Robot\bin\resource\cursorlog\build-pc-combo-refresh.log"
exit /b %ERRORLEVEL%
