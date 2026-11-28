@echo off
rem Builds the three simulators (one per sketch) with MSVC.
setlocal
cd /d "%~dp0"
call "C:\Program Files (x86)\Microsoft Visual Studio\18\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
if not exist bin mkdir bin
set FLAGS=/nologo /std:c++17 /O2 /EHsc /W3 /D_USE_MATH_DEFINES /D_CRT_SECURE_NO_WARNINGS /I . /wd4244 /wd4267 /wd4305
cl %FLAGS% /DFW_KIND=0 sim.cpp /Fobin\sim_orig.obj /Febin\sim_orig.exe || exit /b 1
cl %FLAGS% /DFW_KIND=1 sim.cpp /Fobin\sim_safe.obj /Febin\sim_safe.exe || exit /b 1
cl %FLAGS% /DFW_KIND=2 sim.cpp /Fobin\sim_comp.obj /Febin\sim_comp.exe || exit /b 1
cl %FLAGS% /DFW_KIND=3 sim.cpp /Fobin\sim_s90.obj /Febin\sim_s90.exe || exit /b 1
echo BUILD OK
