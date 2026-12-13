@echo off
rem BIOBUZZ simulator launcher for Windows (double-click it).
rem First run: downloads uv (a small Python manager), a private Python 3.13 and the packages into
rem this folder (.tools and .venv). Nothing is installed system-wide; delete those two folders to undo.
rem Later runs start right away. Arguments go to main.py, e.g.:  run.bat robots\default_robot.json
setlocal
cd /d "%~dp0"
set "ROOT=%~dp0"
set "ROOT=%ROOT:~0,-1%"
set "VPY=%ROOT%\.venv\Scripts\python.exe"
set "UV_PYTHON_INSTALL_DIR=%ROOT%\.tools\python"
set "UV_CACHE_DIR=%ROOT%\.tools\cache"
set "UV_PYTHON_PREFERENCE=only-managed"

if not exist "%VPY%" goto setup
fc /b requirements.txt "%ROOT%\.venv\.installed-requirements" >nul 2>&1 || goto setup
goto run

:setup
set "UV="
if exist "%ROOT%\.tools\uv\uv.exe" set "UV=%ROOT%\.tools\uv\uv.exe"
if not defined UV if exist "%ROOT%\.tools\uv\bin\uv.exe" set "UV=%ROOT%\.tools\uv\bin\uv.exe"
if not defined UV for %%U in (uv.exe) do if not "%%~$PATH:U"=="" set "UV=%%~$PATH:U"
if defined UV goto have_uv
echo == Downloading uv (Python manager) into .tools\uv ...
powershell -NoProfile -ExecutionPolicy Bypass -Command "$env:UV_INSTALL_DIR='%ROOT%\.tools\uv'; $env:UV_NO_MODIFY_PATH='1'; irm https://astral.sh/uv/install.ps1 | iex"
if exist "%ROOT%\.tools\uv\uv.exe" set "UV=%ROOT%\.tools\uv\uv.exe"
if not defined UV if exist "%ROOT%\.tools\uv\bin\uv.exe" set "UV=%ROOT%\.tools\uv\bin\uv.exe"
if not defined UV goto fallback

:have_uv
echo == Setting up Python 3.13 and the packages (first run only) ...
"%UV%" venv --python 3.13 "%ROOT%\.venv" || goto failed
"%UV%" pip install --python "%VPY%" -r requirements.txt || goto failed
goto installed

:fallback
rem uv could not be downloaded: use an installed Python 3.10+ if there is one
where python >nul 2>&1 || goto failed
python -c "import sys; sys.exit(sys.version_info < (3, 10))" || goto failed
echo == Using the installed Python to make the venv ...
python -m venv "%ROOT%\.venv" || goto failed
"%VPY%" -m pip install -r requirements.txt || goto failed

:installed
copy /y requirements.txt "%ROOT%\.venv\.installed-requirements" >nul

:run
"%VPY%" main.py %*
if errorlevel 1 pause
exit /b

:failed
echo.
echo Setup failed. Check your internet connection and run this again.
pause
exit /b 1
