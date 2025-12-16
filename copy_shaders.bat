@echo off
echo ========================================
echo Copying Shader Files to Build Directory
echo ========================================
echo.

REM Set the build directory path
set BUILD_DIR=build\Desktop_Qt_5_15_19_MSVC2019_64bit-Debug\debug

echo Source: shaders\
echo Target: %BUILD_DIR%\shaders\
echo.

REM Create shaders directory in build folder if it doesn't exist
if not exist "%BUILD_DIR%\shaders" (
    echo Creating shaders directory...
    mkdir "%BUILD_DIR%\shaders"
) else (
    echo Shaders directory already exists.
)

REM Copy shader files
echo Copying shader files...
copy /Y shaders\cube.vert "%BUILD_DIR%\shaders\" >nul
copy /Y shaders\cube.frag "%BUILD_DIR%\shaders\" >nul

if %ERRORLEVEL% EQU 0 (
    echo.
    echo ========================================
    echo SUCCESS! Shader files copied.
    echo ========================================
    echo.
    echo Copied files:
    dir /B "%BUILD_DIR%\shaders\"
) else (
    echo.
    echo ========================================
    echo ERROR: Failed to copy shader files!
    echo ========================================
    echo.
    echo Make sure you run this from the project root directory.
)

echo.
pause