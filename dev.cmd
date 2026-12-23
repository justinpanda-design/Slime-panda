@echo off
setlocal
cd /d "%~dp0"
set "PATH=%USERPROFILE%\.cargo\bin;%PATH%"
rem Local Microsoft.Windows.SDK.CPP.x64 NuGet libraries if no system SDK is configured.
if exist "upstream\c\um\x64\kernel32.lib" (
  set "LIB=%CD%\upstream\c\um\x64;%CD%\upstream\c\ucrt\x64;%LIB%"
  for /f "usebackq delims=" %%V in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSROOT=%%V"
  call :msvc
)
cargo %*
exit /b %errorlevel%

:msvc
for /d %%D in ("%VSROOT%\VC\Tools\MSVC\*") do (
  set "PATH=%%D\bin\Hostx64\x64;%PATH%"
  set "LIB=%%D\lib\x64;%LIB%"
)
exit /b
