@echo off
chcp 65001 >nul
setlocal enabledelayedexpansion

echo ==========================================
echo 海洋船舶3-DOF定位控制系统 - 一键启动
echo ==========================================
echo.

REM 简化版启动脚本
echo 正在启动服务...

wsl.exe -d bash -c "cd /home/ubuntu/Documents/supply_platform && bash scripts/start_server.sh" >nul 2>&1 &

echo 等待服务启动...
timeout /t 3 /nobreak >nul

echo.
echo ✓ 服务正在启动...
echo.
echo 请在浏览器中打开: http://localhost:8000
echo.
echo 服务将在后台运行，如需停止请运行: scripts\stop_server.bat
echo.

REM 自动打开浏览器
timeout /t 2 /nobreak >nul
start http://localhost:8000

echo ✓ 浏览器已打开
echo.
echo 如遇到连接问题，请运行: scripts\diagnose_network.bat
echo.

timeout /t 5