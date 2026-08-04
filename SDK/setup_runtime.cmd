@echo off
setlocal EnableDelayedExpansion

rem Organize third-party runtime DLLs into config-specific SDK folders.
rem Debug  -> SDK\<vendor>\bin\x64d\
rem Release -> SDK\<vendor>\bin\x64\
rem Run once after SDK restore or OSG/OpenCV update.

set "SDK=%~dp0"
set "OSG=%SDK%osg\bin"
set "OSG_PLUGINS=%OSG%\osgPlugins-3.6.5"
set "OSG_X64D=%OSG%\x64d"
set "OSG_X64=%OSG%\x64"
set "OCV_SRC=%SDK%opencv\extracted\opencv\build\x64\vc14\bin"
set "OCV_X64D=%SDK%opencv\bin\x64d"
set "OCV_X64=%SDK%opencv\bin\x64"
set "ORT_BIN=%SDK%onnxruntime\bin"
set "ORT_LIB=%SDK%onnxruntime\lib"

echo [setup_runtime] SDK=%SDK%

if not exist "%OSG%" (
  echo ERROR: missing %OSG%
  exit /b 1
)

call :ensure_dir "%OSG_X64D%"
call :ensure_dir "%OSG_X64%"
call :ensure_dir "%OSG_X64D%\osgPlugins-3.6.5"
call :ensure_dir "%OSG_X64%\osgPlugins-3.6.5"

rem --- OSG core DLLs (from legacy flat bin\, if present) ---
if exist "%OSG%\*d.dll" (
  for %%F in ("%OSG%\*d.dll") do copy /Y "%%F" "%OSG_X64D%\" >nul
)
if exist "%OSG%\*.dll" (
  for %%F in ("%OSG%\*.dll") do (
    set "NAME=%%~nxF"
    echo !NAME!| findstr /R /I "d\.dll$" >nul
    if errorlevel 1 copy /Y "%%F" "%OSG_X64%\" >nul
  )
)

rem --- OSG plugins ---
if exist "%OSG_PLUGINS%" (
  for %%F in ("%OSG_PLUGINS%\*d.dll") do copy /Y "%%F" "%OSG_X64D%\osgPlugins-3.6.5\" >nul
  for %%F in ("%OSG_PLUGINS%\*.dll") do (
    set "NAME=%%~nxF"
    echo !NAME!| findstr /R /I "d\.dll$" >nul
    if errorlevel 1 copy /Y "%%F" "%OSG_X64%\osgPlugins-3.6.5\" >nul
  )
)

rem --- OpenCV ---
if exist "%OCV_SRC%" (
  call :ensure_dir "%OCV_X64D%"
  call :ensure_dir "%OCV_X64%"
  if exist "%OCV_SRC%\opencv_world455d.dll" copy /Y "%OCV_SRC%\opencv_world455d.dll" "%OCV_X64D%\" >nul
  if exist "%OCV_SRC%\opencv_videoio_msmf455_64d.dll" copy /Y "%OCV_SRC%\opencv_videoio_msmf455_64d.dll" "%OCV_X64D%\" >nul
  if exist "%OCV_SRC%\opencv_world455.dll" copy /Y "%OCV_SRC%\opencv_world455.dll" "%OCV_X64%\" >nul
  if exist "%OCV_SRC%\opencv_videoio_msmf455_64.dll" copy /Y "%OCV_SRC%\opencv_videoio_msmf455_64.dll" "%OCV_X64%\" >nul
  if exist "%OCV_SRC%\opencv_videoio_ffmpeg455_64.dll" (
    copy /Y "%OCV_SRC%\opencv_videoio_ffmpeg455_64.dll" "%OCV_X64D%\" >nul
    copy /Y "%OCV_SRC%\opencv_videoio_ffmpeg455_64.dll" "%OCV_X64%\" >nul
  )
) else (
  echo WARN: OpenCV prebuilt not found at %OCV_SRC%
)

rem --- ONNX Runtime (same binary for Debug/Release) ---
call :ensure_dir "%ORT_BIN%"
if exist "%ORT_LIB%\onnxruntime.dll" move /Y "%ORT_LIB%\onnxruntime.dll" "%ORT_BIN%\" >nul
if exist "%ORT_LIB%\onnxruntime_providers_shared.dll" move /Y "%ORT_LIB%\onnxruntime_providers_shared.dll" "%ORT_BIN%\" >nul
if exist "%ORT_LIB%\onnxruntime.dll" copy /Y "%ORT_LIB%\onnxruntime.dll" "%ORT_BIN%\" >nul
if exist "%ORT_LIB%\onnxruntime_providers_shared.dll" copy /Y "%ORT_LIB%\onnxruntime_providers_shared.dll" "%ORT_BIN%\" >nul

rem --- Remove legacy flat OSG DLLs (runtime copies live under x64d/x64 only) ---
if exist "%OSG%\*.dll" del /Q "%OSG%\*.dll" >nul 2>&1
if exist "%OSG_PLUGINS%\*.dll" del /Q "%OSG_PLUGINS%\*.dll" >nul 2>&1

echo [setup_runtime] done.
echo   OSG debug : %OSG_X64D%
echo   OSG release: %OSG_X64%
echo   OpenCV debug : %OCV_X64D%
echo   OpenCV release: %OCV_X64%
echo   ONNX Runtime: %ORT_BIN%
exit /b 0

:ensure_dir
if not exist "%~1" mkdir "%~1"
exit /b 0
