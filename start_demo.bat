@echo off
rem Colony picker demo page (tools/demo_server.py). It needs the rig and a Python with sam3: see docs/RIG.md.
rem Set COLONY_PYTHON to that Python's pythonw.exe, or keep it in .venv in this folder.
cd /d "%~dp0"
if not defined COLONY_PYTHON set "COLONY_PYTHON=.venv\Scripts\pythonw.exe"
start "" "%COLONY_PYTHON%" tools\demo_server.py
timeout /t 2 /nobreak >nul
start "" http://127.0.0.1:8765
