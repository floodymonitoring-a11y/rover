@echo off
rem ===============================================================
rem  Locate Python for the rover launchers.
rem  Prefers the Anaconda / Miniconda "base" environment.
rem  Sets PY to the interpreter and puts Anaconda's DLL folders on
rem  PATH so OpenCV / NumPy / PyTorch load correctly.
rem  Called by run_tracker*.bat. Safe to edit.
rem ===============================================================
set "PY="
set "CONDA_BASE="

rem 1) Ask conda where its base lives (works if conda is on PATH)
for /f "usebackq delims=" %%i in (`conda info --base 2^>nul`) do set "CONDA_BASE=%%i"

rem 2) Derive from CONDA_EXE if it is set
if not defined CONDA_BASE if defined CONDA_EXE for %%A in ("%CONDA_EXE%\..\..") do if exist "%%~fA\python.exe" set "CONDA_BASE=%%~fA"

rem 3) Common install locations
if not defined CONDA_BASE if exist "%USERPROFILE%\anaconda3\python.exe"               set "CONDA_BASE=%USERPROFILE%\anaconda3"
if not defined CONDA_BASE if exist "%USERPROFILE%\Anaconda3\python.exe"               set "CONDA_BASE=%USERPROFILE%\Anaconda3"
if not defined CONDA_BASE if exist "%USERPROFILE%\miniconda3\python.exe"              set "CONDA_BASE=%USERPROFILE%\miniconda3"
if not defined CONDA_BASE if exist "%USERPROFILE%\Miniconda3\python.exe"              set "CONDA_BASE=%USERPROFILE%\Miniconda3"
if not defined CONDA_BASE if exist "%LOCALAPPDATA%\anaconda3\python.exe"              set "CONDA_BASE=%LOCALAPPDATA%\anaconda3"
if not defined CONDA_BASE if exist "%LOCALAPPDATA%\Continuum\anaconda3\python.exe"    set "CONDA_BASE=%LOCALAPPDATA%\Continuum\anaconda3"
if not defined CONDA_BASE if exist "%ProgramData%\Anaconda3\python.exe"               set "CONDA_BASE=%ProgramData%\Anaconda3"
if not defined CONDA_BASE if exist "%ProgramData%\miniconda3\python.exe"              set "CONDA_BASE=%ProgramData%\miniconda3"
if not defined CONDA_BASE if exist "C:\Anaconda3\python.exe"                          set "CONDA_BASE=C:\Anaconda3"

if not defined CONDA_BASE goto no_conda
if not exist "%CONDA_BASE%\python.exe" goto no_conda

rem Use Anaconda base and add its library folders so DLLs resolve.
set "PATH=%CONDA_BASE%;%CONDA_BASE%\Library\mingw-w64\bin;%CONDA_BASE%\Library\usr\bin;%CONDA_BASE%\Library\bin;%CONDA_BASE%\Scripts;%CONDA_BASE%\bin;%PATH%"
set "PY=%CONDA_BASE%\python.exe"
goto done

:no_conda
rem Fall back to a project venv, then whatever python is on PATH
if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if not defined PY if exist "%~dp0python\.venv\Scripts\python.exe" set "PY=%~dp0python\.venv\Scripts\python.exe"
if not defined PY set "PY=python"

:done
exit /b 0
