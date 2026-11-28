@echo off
setlocal
cd /d "%~dp0"

set "PY="

where python >nul 2>&1
if not errorlevel 1 (
    python -c "import tkinter" >nul 2>&1
    if not errorlevel 1 set "PY=python"
)
if defined PY goto :launch

where py >nul 2>&1
if not errorlevel 1 (
    py -3 -c "import tkinter" >nul 2>&1
    if not errorlevel 1 set "PY=py -3"
)
if defined PY goto :launch

for %%P in (
    "%LOCALAPPDATA%\Programs\Python\Python313\python.exe"
    "%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
    "%LOCALAPPDATA%\Programs\Python\Python311\python.exe"
) do (
    if exist %%P (
        %%P -c "import tkinter" >nul 2>&1
        if not errorlevel 1 (
            set "PY=%%P"
            goto :launch
        )
    )
)

echo [ERROR] Python 3 (with tkinter) not found.
pause
exit /b 1

:launch
%PY% "s5_ttl_gui.py"
if errorlevel 1 pause
