@echo off
rem Rebuild all artifacts into dist\ :
rem   dist\simulink2lua-<ver>-py3-none-any.whl   Python package (pip install)
rem   dist\simulink2lua-<ver>.tar.gz             source distribution
rem   dist\Simulink2Lua.exe                      standalone GUI (PyInstaller, needs Tk)
setlocal
cd /d "%~dp0"
echo [1/2] Building standalone GUI exe (Python 3.11 with Tk)...
py -3.11 -m PyInstaller --noconfirm --clean Simulink2Lua.spec
if errorlevel 1 exit /b 1
echo [2/2] Building wheel and sdist...
python -m build
if errorlevel 1 exit /b 1
echo Done. Artifacts are in dist\.
