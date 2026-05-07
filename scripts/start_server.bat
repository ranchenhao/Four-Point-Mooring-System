@echo off
chcp 65001 >nul
setlocal enabledelayedexpansion

echo ==========================================
echo 海洋船舶3-DOF定位控制系统 - Windows启动器
echo ==========================================
echo.

REM 检查WSL是否可用
where wsl.exe >nul 2>&1
if %errorlevel% neq 0 (
    echo [错误] 未找到WSL，请确保已安装WSL
    pause
    exit /b 1
)

echo [1/3] 检查WSL环境...
wsl.exe --list --verbose | findstr /i "Ubuntu" >nul 2>&1
if %errorlevel% neq 0 (
    echo [错误] 未找到Ubuntu WSL实例
    pause
    exit /b 1
)
echo ✓ WSL环境正常
echo.

REM 检查项目目录
echo [2/3] 检查项目目录...
set "PROJECT_DIR=%~dp0.."
set "PROJECT_DIR=%PROJECT_DIR:\=/%"
set "PROJECT_DIR=%PROJECT_DIR:C:/=C:/mnt/c/%"
set "PROJECT_DIR=%PROJECT_DIR:D:/=D:/mnt/d/%"
set "PROJECT_DIR=%PROJECT_DIR:E:/=E:/mnt/e/%"

REM 转换Windows路径到WSL路径
wsl.exe -d bash -c "test -d /home/ubuntu/Documents/supply_platform" 2>nul
if %errorlevel% neq 0 (
    echo [错误] 项目目录不存在: /home/ubuntu/Documents/supply_platform
    echo        请确保项目在正确的位置
    pause
    exit /b 1
)
echo ✓ 项目目录存在
echo.

REM 获取WSL IP地址
echo [3/3] 获取网络信息...
for /f "delims=" %%i in ('wsl.exe -d bash -c "hostname -I 2>/dev/null | awk '{print \$1}'"') do set WSL_IP=%%i
if "%WSL_IP%"=="" (
    echo [警告] 无法获取WSL IP地址，将使用localhost
    set WSL_IP=localhost
) else (
    echo ✓ WSL IP地址: %WSL_IP%
)
echo.

REM 检查端口占用
echo 检查端口占用情况...
netstat -ano | findstr ":8000" >nul 2>&1
if %errorlevel% equ 0 (
    echo [警告] 端口8000已被占用，可能已有服务运行
)

netstat -ano | findstr ":8765" >nul 2>&1
if %errorlevel% equ 0 (
    echo [警告] 端口8765已被占用，可能已有服务运行
)

netstat -ano | findstr ":10502" >nul 2>&1
if %errorlevel% equ 0 (
    echo [警告] 端口502已被占用，可能已有服务运行
)
echo.

REM 启动WSL服务
echo ==========================================
echo 启动服务中...
echo ==========================================
echo.

start "Supply Platform Server" wsl.exe -d bash -c "cd /home/ubuntu/Documents/supply_platform && bash scripts/start_server.sh"

echo 等待服务启动...
timeout /t 5 /nobreak >nul

echo.
echo ==========================================
echo ✓ 服务启动完成!
echo ==========================================
echo.
echo 访问地址:
echo   - Web UI:       http://localhost:8000
echo   - WSL直接访问: http://%WSL_IP%:8000
echo.
echo 按1键打开浏览器，按2键查看服务日志，按其他键退出
choice /c 12 /n /m "请选择: "

if %errorlevel% equ 1 (
    echo.
    echo 正在打开浏览器...
    start http://localhost:8000
    echo ✓ 浏览器已打开
)

if %errorlevel% equ 2 (
    echo.
    echo 服务日志在新的终端窗口中查看
    echo 要停止服务，请关闭"Supply Platform Server"窗口或按Ctrl+C
)

echo.
echo 要停止服务，请关闭"Supply Platform Server"窗口
echo 或在WSL中运行: pkill -f "start_server.sh"
echo.
pause