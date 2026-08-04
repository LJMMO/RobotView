@echo off
setlocal EnableDelayedExpansion

rem Download PCL 1.12.1 AllInOne (msvc2019-win64), install under SDK/pcl,
rem copy .lib/.dll into the unified Robot bin folders, then strip binaries
rem from SDK so only headers (and related code) remain.
rem
rem Usage: setup_pcl.cmd

set "SDK_PCL=%~dp0"
set "PCL_ROOT=%SDK_PCL%PCL-1.12.1"
set "CACHE=%SDK_PCL%_cache"
set "INSTALLER=%CACHE%\PCL-1.12.1-AllInOne-msvc2019-win64.exe"
set "URL_PRIMARY=https://github.com/PointCloudLibrary/pcl/releases/download/pcl-1.12.1/PCL-1.12.1-AllInOne-msvc2019-win64.exe"
set "URL_MIRROR=https://ghfast.top/https://github.com/PointCloudLibrary/pcl/releases/download/pcl-1.12.1/PCL-1.12.1-AllInOne-msvc2019-win64.exe"
set "BIN_DEBUG=%SDK_PCL%..\..\bin\x64d"
set "BIN_RELEASE=%SDK_PCL%..\..\bin\x64"
set "LOG_DIR=%SDK_PCL%..\..\bin\resource\cursorlog"

if not exist "%CACHE%" mkdir "%CACHE%"
if not exist "%BIN_DEBUG%" mkdir "%BIN_DEBUG%"
if not exist "%BIN_RELEASE%" mkdir "%BIN_RELEASE%"
if not exist "%LOG_DIR%" mkdir "%LOG_DIR%"

if not exist "%INSTALLER%" goto :download
for %%A in ("%INSTALLER%") do set "ISZ=%%~zA"
if "!ISZ!"=="" goto :download
rem Expect roughly 299MB; refuse tiny/partial files.
if !ISZ! LSS 200000000 (
  echo [pcl] installer too small ^(!ISZ! bytes^), re-downloading...
  del /f /q "%INSTALLER%" >nul 2>&1
  goto :download
)
echo [pcl] using cached installer ^(!ISZ! bytes^)
goto :install

:download
echo [pcl] downloading AllInOne installer...
curl.exe -L --fail --retry 3 --retry-delay 2 -o "%INSTALLER%" "%URL_MIRROR%"
if errorlevel 1 (
  echo [pcl] mirror failed, trying GitHub...
  curl.exe -L --fail --retry 3 --retry-delay 2 -o "%INSTALLER%" "%URL_PRIMARY%"
)
if not exist "%INSTALLER%" (
  echo [pcl] ERROR: download failed
  exit /b 1
)
for %%A in ("%INSTALLER%") do set "ISZ=%%~zA"
if !ISZ! LSS 200000000 (
  echo [pcl] ERROR: downloaded file too small ^(!ISZ! bytes^)
  exit /b 1
)
echo [pcl] download ok ^(!ISZ! bytes^)

:install
set "PCL_HEADER=%PCL_ROOT%\include\pcl-1.12\pcl\point_cloud.h"
if exist "%PCL_HEADER%" (
  echo [pcl] already installed at "%PCL_ROOT%"
  goto :deploy
)

echo [pcl] silent install to "%PCL_ROOT%" ...
if exist "%PCL_ROOT%" rmdir /s /q "%PCL_ROOT%" >nul 2>&1
"%INSTALLER%" /S /D=%PCL_ROOT%
if not exist "%PCL_HEADER%" (
  rem Some NSIS builds ignore /D; fall back to default Program Files then junction.
  if exist "C:\Program Files\PCL 1.12.1\include\pcl-1.12\pcl\point_cloud.h" (
    echo [pcl] installed to Program Files, linking into SDK...
    mklink /J "%PCL_ROOT%" "C:\Program Files\PCL 1.12.1"
  )
)
if not exist "%PCL_HEADER%" (
  echo [pcl] ERROR: install failed - missing "%PCL_HEADER%"
  exit /b 1
)

:deploy
echo [pcl] deploying libs/dlls to bin\x64d and bin\x64, then stripping SDK binaries...
call "%SDK_PCL%cleanup_pcl_sdk_binaries.cmd"
exit /b %ERRORLEVEL%
