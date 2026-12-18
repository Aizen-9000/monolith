@echo off
rem Build the C99 filter program with the MSVC compiler (cl.exe).
rem cl.exe needs the Visual Studio environment, so this script first
rem loads the VS 2022 Build Tools x64 settings (vcvars64.bat).
rem /std:c11 is the closest MSVC option to C99; the code uses only C99.
setlocal
set "PATH=C:\Program Files (x86)\Microsoft Visual Studio\Installer;%PATH%"
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
cd /d "%~dp0.."
if not exist build mkdir build
cl /nologo /std:c11 /W4 /O2 /Fe:build\filter_app.exe src\filter_app.c
if errorlevel 1 exit /b 1
echo build ok: build\filter_app.exe
endlocal
