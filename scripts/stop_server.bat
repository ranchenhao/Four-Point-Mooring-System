@echo off
chcp 65001 >nul

echo ==========================================
echo 停止海洋船舶3-DOF定位控制系统
echo ==========================================
echo.

REM 检查WSL是否可用
where wsl.exe >nul 2>&1
if %errorlevel% neq 0 (
    echo [错误] 未找到WSL
    pause
    exit /b 1
)

echo 正在停止WSL中的服务...
wsl.exe -d bash -c "
    echo 停止仿真服务器...
    pkill -f 'python -m simulation.main' 2>/dev/null

    echo 停止交互服务器...
    pkill -f 'python -m interaction.server.main' 2>/dev/null

    echo 停止Web UI服务器...
    pkill -f 'python -m http.server 8000' 2>/dev/null

    echo 停止启动脚本...
    pkill -f 'start_server.sh' 2>/dev/null

    echo 检查端口占用...
    if lsof -i :8000 2>/dev/null | grep -q LISTEN; then
        echo 警告: 端口8000仍被占用
        lsof -i :8000 | grep LISTEN
    fi

    if lsof -i :8765 2>/dev/null | grep -q LISTEN; then
        echo 警告: 端口8765仍被占用
        lsof -i :8765 | grep LISTEN
    fi

    if lsof -i :10502 2>/dev/null | grep -q LISTEN; then
        echo 警告: 端口502仍被占用
        lsof -i :10502 | grep LISTEN
    fi

    echo ✓ 服务停止完成
"

echo.
echo ==========================================
echo ✓ 所有服务已停止
echo ==========================================
echo.
pause