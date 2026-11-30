@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "HCANBUS_DLL="
set "TCL_LIBRARY=%~dp0runtime\tcl\tcl8.6"
set "TK_LIBRARY=%~dp0runtime\tcl\tk8.6"
set "MPLCONFIGDIR=%~dp0缓存\matplotlib"
if not exist "%~dp0runtime\python.exe" (
  echo 请先将整个压缩包解压到同一个文件夹，再运行此入口。
  pause
  exit /b 1
)
"%~dp0runtime\python.exe" -X utf8 "%~dp0环境检查.py"
set "CHECK_EXIT=%ERRORLEVEL%"
pause
exit /b %CHECK_EXIT%
