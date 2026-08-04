@echo off
setlocal EnableDelayedExpansion

rem Sync OCCT third-party and resource files into Robot SDK layout.
rem
rem Robot SDK layout (see RobotOcct.props):
rem   SDK\occt\include\          -> junction to E:\OCCT\build\inc
rem   SDK\occt\src\              -> OCCT runtime resources
rem   SDK\occt\3rdparty\include\ -> FreeType headers (compile)
rem   SDK\occt\3rdparty\lib\     -> FreeType import lib (Static mode only)
rem
rem Note: E:\OCCT\build\src is the CMake build tree (vcxproj/obj), not OCCT
rem resources. Resource files live in E:\OCCT\OCCT-7_9_3\src and are copied
rem into SDK\occt\src per OCCT install convention (INSTALL_DIR_RESOURCE=src).

set "SDK_OCCT=E:\Robot\SDK\occt"
set "OCCT_BUILD=E:\OCCT\build"
set "OCCT_SRC=E:\OCCT\OCCT-7_9_3"
set "OCCT_3RD=E:\OCCT\product"
set "FREETYPE=%OCCT_3RD%\freetype-2.5.5-vc14-64"

if not exist "%OCCT_BUILD%\CMakeCache.txt" (
    echo [ERROR] OCCT build tree not found: %OCCT_BUILD%
    exit /b 1
)
if not exist "%OCCT_SRC%\CMakeLists.txt" (
    echo [ERROR] OCCT source not found: %OCCT_SRC%
    exit /b 1
)

echo [1/4] Regenerate OCCT headers in %OCCT_BUILD%\inc if missing ...
if not exist "%OCCT_BUILD%\inc\Standard_Version.hxx" (
    where cmake >nul 2>&1
    if errorlevel 1 (
        echo [WARN] cmake not in PATH; skip header generation.
        echo        Run CMake configure on %OCCT_BUILD% manually if compile fails.
    ) else (
        cmake -S "%OCCT_SRC%" -B "%OCCT_BUILD%"
        if errorlevel 1 (
            echo [ERROR] CMake configure failed.
            exit /b 1
        )
    )
)
if exist "%OCCT_BUILD%\inc\Standard_Version.hxx" (
    echo       Headers OK: %OCCT_BUILD%\inc
) else (
    echo [WARN] %OCCT_BUILD%\inc still empty. OCCT compile may fail until CMake configure succeeds.
)

echo [2/4] Link SDK include -^> %OCCT_BUILD%\inc ...
if exist "%SDK_OCCT%\include" (
    rmdir "%SDK_OCCT%\include" 2>nul
)
if exist "%OCCT_BUILD%\inc" (
    mklink /J "%SDK_OCCT%\include" "%OCCT_BUILD%\inc"
    if errorlevel 1 (
        echo [ERROR] Failed to create include junction. Run as Administrator.
        exit /b 1
    )
)

echo [3/4] Copy FreeType third-party into SDK\occt\3rdparty ...
if not exist "%SDK_OCCT%\3rdparty\lib" mkdir "%SDK_OCCT%\3rdparty\lib"
if not exist "%SDK_OCCT%\3rdparty\include" mkdir "%SDK_OCCT%\3rdparty\include"
if not exist "%FREETYPE%\lib\freetype.lib" (
    echo [ERROR] FreeType not found: %FREETYPE%
    exit /b 1
)
copy /Y "%FREETYPE%\lib\freetype.lib" "%SDK_OCCT%\3rdparty\lib\" >nul
xcopy /E /I /Y /Q "%FREETYPE%\include\*" "%SDK_OCCT%\3rdparty\include\" >nul
echo       FreeType: %SDK_OCCT%\3rdparty

echo [4/4] Copy OCCT runtime resources into SDK\occt\src ...
if not exist "%SDK_OCCT%\src" mkdir "%SDK_OCCT%\src"

set "RESOURCE_DIRS=DrawResources Resource StdResource XmlOcafResource XRResources XSTEPResource Message SHMessage XSMessage Shaders Textures"
for %%D in (%RESOURCE_DIRS%) do (
    if exist "%OCCT_SRC%\src\%%D" (
        echo       Copy %%D ...
        if not exist "%SDK_OCCT%\src\%%D" mkdir "%SDK_OCCT%\src\%%D"
        xcopy /E /I /Y /Q "%OCCT_SRC%\src\%%D\*" "%SDK_OCCT%\src\%%D\" >nul
    )
)

echo.
echo Done. OCCT SDK at %SDK_OCCT%
echo   include  -^> %OCCT_BUILD%\inc
echo   src      - OCCT resources (STEP/IGES messages, shaders, textures, ...)
echo   3rdparty - FreeType headers + freetype.lib
echo.
echo Shared OCCT DLLs remain in %OCCT_BUILD%\win64\vc14\bind (Debug) or bin (Release)
endlocal
exit /b 0
