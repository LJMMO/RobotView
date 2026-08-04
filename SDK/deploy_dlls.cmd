@echo off
setlocal EnableDelayedExpansion

rem Deploy runtime DLLs to the unified Robot output folder ONLY:
rem   Debug   -> <repo>\bin\x64d
rem   Release -> <repo>\bin\x64
rem Usage: deploy_dlls.cmd Debug^|Release OUTDIR
rem
rem PostBuild must call: deploy_dlls.cmd Config "$(OutDir)."
rem Appending a dot avoids cmd treating a trailing backslash as quote-escape.

set "CONFIG=%~1"
set "OUTDIR=%~2"
if "%CONFIG%"=="" goto :usage
if "%OUTDIR%"=="" goto :usage

rem Strip PostBuild sentinel dot; keep directory separator from OutDir.
if "%OUTDIR:~-1%"=="." set "OUTDIR=%OUTDIR:~0,-1%"

if not exist "%OUTDIR%" mkdir "%OUTDIR%"

set "SDK=%~dp0"
set "OCCT_DEBUG=E:\OCCT\build\win64\vc14\bind"
set "OCCT_RELEASE=E:\OCCT\build\win64\vc14\bin"
set "FREETYPE_BIN=E:\OCCT\product\freetype-2.5.5-vc14-64\bin"
set "ORT_BIN=%SDK%onnxruntime\bin"

if /I "%CONFIG%"=="Debug" (
  set "SDK_RUNTIME=%SDK%runtime\x64d"
  set "OSG_BIN=%SDK%osg\bin\x64d"
  set "OPENCV_BIN=%SDK%opencv\bin\x64d"
  set "OCCT_BIN=%OCCT_DEBUG%"
  goto :deploy
)
if /I "%CONFIG%"=="Release" (
  set "SDK_RUNTIME=%SDK%runtime\x64"
  set "OSG_BIN=%SDK%osg\bin\x64"
  set "OPENCV_BIN=%SDK%opencv\bin\x64"
  set "OCCT_BIN=%OCCT_RELEASE%"
  if not exist "%OCCT_RELEASE%\TKBO.dll" set "OCCT_BIN=%OCCT_DEBUG%"
  goto :deploy
)
goto :usage

:deploy
set "OSG_PLUGINS=%OSG_BIN%\osgPlugins-3.6.5"
set "OUT_PLUGINS=%OUTDIR%osgPlugins-3.6.5"

if exist "%OSG_BIN%" (
  for %%F in ("%OSG_BIN%\*.dll") do copy /Y "%%F" "%OUTDIR%" >nul
)
if exist "%OSG_PLUGINS%" (
  if not exist "%OUT_PLUGINS%" mkdir "%OUT_PLUGINS%"
  for %%F in ("%OSG_PLUGINS%\*.dll") do copy /Y "%%F" "%OUT_PLUGINS%" >nul
)
if exist "%OCCT_BIN%" (
  for %%F in ("%OCCT_BIN%\*.dll") do copy /Y "%%F" "%OUTDIR%" >nul
)
if exist "%FREETYPE_BIN%\freetype.dll" copy /Y "%FREETYPE_BIN%\freetype.dll" "%OUTDIR%" >nul
if exist "%OPENCV_BIN%" (
  for %%F in ("%OPENCV_BIN%\*.dll") do copy /Y "%%F" "%OUTDIR%" >nul
)
if exist "%ORT_BIN%" (
  for %%F in ("%ORT_BIN%\*.dll") do copy /Y "%%F" "%OUTDIR%" >nul
)

rem RobWork/Boost binaries already live only under OUTDIR.
rem Do not pull libs from SDK/robwork - headers only there.

if exist "%SDK_RUNTIME%" (
  for %%F in ("%SDK_RUNTIME%\*.dll") do copy /Y "%%F" "%OUTDIR%" >nul
  if exist "%SDK_RUNTIME%\osgPlugins-3.6.5" (
    if not exist "%OUT_PLUGINS%" mkdir "%OUT_PLUGINS%"
    for %%F in ("%SDK_RUNTIME%\osgPlugins-3.6.5\*.dll") do copy /Y "%%F" "%OUT_PLUGINS%" >nul
  )
)

echo [deploy] done -^> %OUTDIR%
goto :done

:usage
echo Usage: deploy_dlls.cmd Debug^|Release OUTDIR
echo Runtime DLLs are deployed ONLY to bin\x64d ^(Debug^) or bin\x64 ^(Release^).
exit /b 1

:done
endlocal
exit /b 0
