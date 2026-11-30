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
start "" "%~dp0runtime\pythonw.exe" "%~dp0应用\上位机-1109\生产上位机.pyw" --模拟
