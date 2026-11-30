@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo 请右键以管理员身份运行。仅安装与连接设备硬件ID匹配的串口驱动。
pnputil /add-driver "%~dp0CH340_CH341\*.inf" /subdirs /install
pnputil /add-driver "%~dp0CH343_CH9102\*.inf" /subdirs /install
pause
