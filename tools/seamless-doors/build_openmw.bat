@echo off
rem Configures and builds OpenMW (RelWithDebInfo, Visual Studio 2022, 64-bit) from the repository two folders up,
rem with OpenMW's own CI script, which downloads the prebuilt dependencies into deps\ the first time.
rem Needs on PATH: CMake (the one from Visual Studio will do), 7-Zip (7z), vswhere (in the Visual Studio
rem Installer folder) and Git for Windows (bash and its usr\bin tools), Git's bash ahead of WSL's.
rem Logs go to logs\ next to this script.
setlocal
set "LOGS=%~dp0logs"
if not exist "%LOGS%" mkdir "%LOGS%"
cd /d "%~dp0..\.."
echo [%date% %time%] configure start > "%LOGS%\status.txt"
bash CI/before_script.msvc.sh -c RelWithDebInfo -p Win64 -v 2022 -k -V > "%LOGS%\configure.log" 2>&1
if errorlevel 1 (
  echo [%date% %time%] configure FAILED >> "%LOGS%\status.txt"
  echo Configure failed, see %LOGS%\configure.log
  pause
  exit /b 1
)
echo [%date% %time%] build start >> "%LOGS%\status.txt"
cmake --build MSVC2022_64 --config RelWithDebInfo --parallel --target openmw openmw-launcher > "%LOGS%\build.log" 2>&1
if errorlevel 1 (
  echo [%date% %time%] build FAILED >> "%LOGS%\status.txt"
  echo Build failed, see %LOGS%\build.log
  pause
  exit /b 1
)
echo [%date% %time%] build OK >> "%LOGS%\status.txt"
echo Done.
pause
