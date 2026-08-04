@echo off
setlocal EnableDelayedExpansion

rem Deploy PCL/3rdParty binaries into unified Robot bin, then strip them from SDK
rem so SDK/pcl keeps headers (and cmake/share optional) only.
rem
rem Usage: cleanup_pcl_sdk_binaries.cmd

set "SDK_PCL=%~dp0"
set "PCL_ROOT=%SDK_PCL%PCL-1.12.1"
set "BIN_DEBUG=%SDK_PCL%..\..\bin\x64d"
set "BIN_RELEASE=%SDK_PCL%..\..\bin\x64"
set "LOG=%SDK_PCL%..\..\bin\resource\cursorlog\cleanup-pcl-sdk.log"

if not exist "%PCL_ROOT%\include\pcl-1.12\pcl\point_cloud.h" (
  echo [pcl-cleanup] ERROR: PCL headers not found at "%PCL_ROOT%"
  exit /b 1
)

if not exist "%BIN_DEBUG%" mkdir "%BIN_DEBUG%"
if not exist "%BIN_RELEASE%" mkdir "%BIN_RELEASE%"
if not exist "%SDK_PCL%..\..\bin\resource\cursorlog" mkdir "%SDK_PCL%..\..\bin\resource\cursorlog"

echo [pcl-cleanup] start > "%LOG%"
echo [pcl-cleanup] PCL_ROOT=%PCL_ROOT%
echo [pcl-cleanup] deploying binaries to bin\x64d and bin\x64 ...

call :copy_glob "%PCL_ROOT%\bin\*.dll" "%BIN_DEBUG%"
call :copy_glob "%PCL_ROOT%\bin\*.dll" "%BIN_RELEASE%"
call :copy_glob "%PCL_ROOT%\lib\*.lib" "%BIN_DEBUG%"
call :copy_glob "%PCL_ROOT%\lib\*.lib" "%BIN_RELEASE%"

for %%D in (Boost FLANN Qhull OpenNI2 VTK) do (
  if exist "%PCL_ROOT%\3rdParty\%%D\bin" (
    call :copy_glob "%PCL_ROOT%\3rdParty\%%D\bin\*.dll" "%BIN_DEBUG%"
    call :copy_glob "%PCL_ROOT%\3rdParty\%%D\bin\*.dll" "%BIN_RELEASE%"
  )
  if exist "%PCL_ROOT%\3rdParty\%%D\lib" (
    call :copy_glob "%PCL_ROOT%\3rdParty\%%D\lib\*.dll" "%BIN_DEBUG%"
    call :copy_glob "%PCL_ROOT%\3rdParty\%%D\lib\*.dll" "%BIN_RELEASE%"
    call :copy_glob "%PCL_ROOT%\3rdParty\%%D\lib\*.lib" "%BIN_DEBUG%"
    call :copy_glob "%PCL_ROOT%\3rdParty\%%D\lib\*.lib" "%BIN_RELEASE%"
  )
)
if exist "%PCL_ROOT%\3rdParty\OpenNI2\Redist" (
  call :copy_glob "%PCL_ROOT%\3rdParty\OpenNI2\Redist\*.dll" "%BIN_DEBUG%"
  call :copy_glob "%PCL_ROOT%\3rdParty\OpenNI2\Redist\*.dll" "%BIN_RELEASE%"
)

if not exist "%BIN_DEBUG%\pcl_commond.dll" if not exist "%BIN_DEBUG%\pcl_common.dll" (
  echo [pcl-cleanup] ERROR: pcl_common DLL missing in bin\x64d after deploy
  exit /b 1
)
if not exist "%BIN_DEBUG%\pcl_commond.lib" if not exist "%BIN_DEBUG%\pcl_common.lib" (
  echo [pcl-cleanup] ERROR: pcl_common import lib missing in bin\x64d after deploy
  exit /b 1
)

echo [pcl-cleanup] stripping binaries from SDK ...
call :rm_dir "%PCL_ROOT%\bin"
call :rm_dir "%PCL_ROOT%\lib"
for %%D in (Boost FLANN Qhull OpenNI2 VTK) do (
  call :rm_dir "%PCL_ROOT%\3rdParty\%%D\bin"
  call :rm_dir "%PCL_ROOT%\3rdParty\%%D\lib"
  call :rm_dir "%PCL_ROOT%\3rdParty\%%D\Redist"
)

rem Optional bulky non-header trees (docs / cmake packages). Keep includes.
call :rm_dir "%PCL_ROOT%\share"
call :rm_dir "%PCL_ROOT%\cmake"
if exist "%PCL_ROOT%\Uninstall.exe" del /f /q "%PCL_ROOT%\Uninstall.exe" >nul 2>&1

rem Robot only needs PCL + Eigen + Boost + FLANN headers; drop unused 3rdParty trees.
call :rm_dir "%PCL_ROOT%\3rdParty\VTK"
call :rm_dir "%PCL_ROOT%\3rdParty\Qhull"
call :rm_dir "%PCL_ROOT%\3rdParty\OpenNI2"

echo [pcl-cleanup] verifying headers remain ...
if not exist "%PCL_ROOT%\include\pcl-1.12\pcl\point_cloud.h" (
  echo [pcl-cleanup] ERROR: pcl headers missing after cleanup
  exit /b 1
)
if not exist "%PCL_ROOT%\3rdParty\Eigen\eigen3\Eigen\Core" (
  echo [pcl-cleanup] ERROR: Eigen headers missing after cleanup
  exit /b 1
)
if not exist "%PCL_ROOT%\3rdParty\FLANN\include\flann\flann.hpp" (
  if not exist "%PCL_ROOT%\3rdParty\FLANN\include\flann\flann.h" (
    echo [pcl-cleanup] WARNING: FLANN headers path may differ - check include
  )
)

echo [pcl-cleanup] done >> "%LOG%"
echo [pcl-cleanup] done
echo [pcl-cleanup] headers: %PCL_ROOT%\include  +  3rdParty\*\include
echo [pcl-cleanup] runtime: %BIN_DEBUG%  /  %BIN_RELEASE%
echo [pcl-cleanup] log: %LOG%
exit /b 0

:copy_glob
if exist %1 (
  copy /Y %1 %2\ >> "%LOG%" 2>&1
)
exit /b 0

:rm_dir
if exist %1 (
  echo [pcl-cleanup] remove %1
  echo remove %1 >> "%LOG%"
  rmdir /s /q %1
)
exit /b 0
