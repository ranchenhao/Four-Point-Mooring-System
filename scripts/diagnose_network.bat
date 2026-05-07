@echo off
chcp 65001 >nul

echo ==========================================
echo 网络诊断工具 - Windows版本
echo ==========================================
echo.

REM 检查WSL
echo [1/6] 检查WSL环境...
where wsl.exe >nul 2>&1
if %errorlevel% neq 0 (
    echo ✗ WSL未安装或未添加到PATH
    echo   请安装WSL并重启计算机
    goto :error
) else (
    echo ✓ WSL已安装
)

REM 检查WSL实例
echo.
echo [2/6] 检查WSL实例...
wsl.exe --list --verbose | findstr /i "Ubuntu" >nul 2>&1
if %errorlevel% neq 0 (
    echo ✗ 未找到Ubuntu WSL实例
    echo   请先安装Ubuntu WSL
    goto :error
) else (
    echo ✓ Ubuntu WSL实例存在
)

REM 获取WSL版本
echo.
echo [3/6] WSL版本信息:
wsl.exe --version 2>nul
echo.

REM 检查端口占用
echo [4/6] 检查端口占用状态:
echo.
echo   端口 8000 (Web UI):
netstat -ano | findstr ":8000" | findstr "LISTENING" >nul 2>&1
if %errorlevel% equ 0 (
    echo   ✓ 端口8000正在监听
    netstat -ano | findstr ":8000" | findstr "LISTENING" | head -1 | findstr /R "[0-9]*$" >nul && (
        for /f "tokens=5" %%a in ('netstat -ano ^| findstr ":8000" ^| findstr "LISTENING"') do (
            echo   进程ID: %%a
            tasklist /FI "PID eq %%a" /FO TABLE | findstr /V "Image Name"
        )
    )
) else (
    echo   ✗ 端口8000未在监听
)

echo.
echo   端口 8765 (WebSocket):
netstat -ano | findstr ":8765" | findstr "LISTENING" >nul 2>&1
if %errorlevel% equ 0 (
    echo   ✓ 端口8765正在监听
    for /f "tokens=5" %%a in ('netstat -ano ^| findstr ":8765" ^| findstr "LISTENING"') do (
        echo   进程ID: %%a
        tasklist /FI "PID eq %%a" /FO TABLE | findstr /V "Image Name"
    )
) else (
    echo   ✗ 端口8765未在监听
)

echo.
echo   端口 10502 (仿真服务器):
netstat -ano | findstr ":10502" | findstr "LISTENING" >nul 2>&1
if %errorlevel% equ 0 (
    echo   ✓ 端口502正在监听
    for /f "tokens=5" %%a in ('netstat -ano ^| findstr ":10502" ^| findstr "LISTENING"') do (
        echo   进程ID: %%a
        tasklist /FI "PID eq %%a" /FO TABLE | findstr /V "Image Name"
    )
) else (
    echo   ✗ 端口502未在监听
)

REM 测试WSL内部连接
echo.
echo [5/6] 测试WSL内部服务连接:
echo.
echo   测试Web UI服务:
wsl.exe -d bash -c "curl -s -o /dev/null -w '%%{http_code}' http://localhost:8000 2>/dev/null" 2>nul | findstr "200" >nul 2>&1
if %errorlevel% equ 0 (
    echo   ✓ WSL内部Web UI服务正常 (HTTP 200)
) else (
    echo   ✗ WSL内部Web UI服务异常
)

echo   测试WebSocket服务:
wsl.exe -d bash -c "timeout 2 bash -c 'echo > /dev/tcp/localhost/8765' 2>/dev/null" 2>nul
if %errorlevel% equ 0 (
    echo   ✓ WSL内部WebSocket服务可连接
) else (
    echo   ✗ WSL内部WebSocket服务不可连接
)

REM 测试Windows到WSL连接
echo.
echo [6/6] 测试Windows到WSL连接:
echo.
echo   获取WSL IP地址:
for /f "delims=" %%i in ('wsl.exe -d bash -c "hostname -I 2>/dev/null | awk '{print \$1}'"') do set WSL_IP=%%i
if "%WSL_IP%"=="" (
    echo   ✗ 无法获取WSL IP地址
    echo   建议检查WSL网络配置
) else (
    echo   ✓ WSL IP地址: %WSL_IP%

    echo   测试Windows到WSL Web UI连接:
    curl -s -o nul -w "%%{http_code}" http://%WSL_IP%:8000 2>nul | findstr "200" >nul 2>&1
    if %errorlevel% equ 0 (
        echo   ✓ 可通过 http://%WSL_IP%:8000 访问
    ) else (
        echo   ✗ 无法通过 http://%WSL_IP%:8000 访问
        echo   可能原因: WSL2 localhost转发未启用或防火墙阻止
    )
)

REM 总结
echo.
echo ==========================================
echo 诊断总结
echo ==========================================
echo.

REM 检查所有端口
set ALL_PORTS_OK=1
netstat -ano | findstr ":8000" | findstr "LISTENING" >nul 2>&1 || set ALL_PORTS_OK=0
netstat -ano | findstr ":8765" | findstr "LISTENING" >nul 2>&1 || set ALL_PORTS_OK=0
netstat -ano | findstr ":10502" | findstr "LISTENING" >nul 2>&1 || set ALL_PORTS_OK=0

if %ALL_PORTS_OK% equ 1 (
    echo ✓ 所有服务端口正常
    echo.
    echo 访问方式:
    echo   1. 在浏览器中打开: http://localhost:8000
    echo   2. 或使用WSL IP: http://%WSL_IP%:8000
    echo.
    echo 如果浏览器仍显示"未连接"，请:
    echo   1. 刷新浏览器页面
    echo   2. 检查浏览器控制台是否有错误信息
    echo   3. 确认JavaScript已启用
    goto :end
) else (
    echo ✗ 部分服务端口未正常监听
    echo.
    echo 建议操作:
    echo   1. 运行 scripts\start_server.bat 启动所有服务
    echo   2. 运行 scripts\stop_server.bat 停止现有服务后重新启动
    echo   3. 检查是否有防火墙阻止端口访问
    echo   4. 重启WSL: wsl --shutdown
    goto :end
)

:error
echo.
echo ==========================================
echo 诊断完成，发现问题
echo ==========================================
echo 请根据上述错误信息进行修复
echo.

:end
echo.
pause