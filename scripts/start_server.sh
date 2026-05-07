#!/bin/bash

# 海洋船舶3-DOF定位控制系统 - Linux/WSL启动脚本
# 包含自动监控和故障恢复功能

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

cd "$PROJECT_ROOT"
export PYTHONPATH="$PROJECT_ROOT"

LOG_LEVEL="INFO"

show_usage() {
    echo "用法: $0 [-l|--log-level LEVEL]"
    echo ""
    echo "参数:"
    echo "  -l, --log-level LEVEL  设置日志级别 (DEBUG|INFO|WARNING|ERROR)"
    echo ""
    echo "示例:"
    echo "  $0                    # 默认INFO级别"
    echo "  $0 -l debug           # 详细日志"
    echo "  $0 --log-level error  # 仅错误"
    exit 1
}

while [[ $# -gt 0 ]]; do
    case $1 in
        -l|--log-level)
            LOG_LEVEL="$2"
            shift 2
            ;;
        -h|--help)
            show_usage
            ;;
        *)
            echo "未知参数: $1"
            show_usage
            ;;
    esac
done

export LOG_LEVEL

echo "=========================================="
echo "启动海洋船舶3-DOF定位控制系统"
echo "=========================================="
echo "日志级别: $LOG_LEVEL"

# 创建数据目录
mkdir -p data

# 获取WSL IP地址
WSL_IP=$(hostname -I | awk '{print $1}')
echo "检测到WSL IP地址: $WSL_IP"

# 启动仿真服务器
echo ""
echo "1. 启动仿真服务器..."
python -m simulation.main &
SIMULATION_PID=$!
echo "   仿真服务器PID: $SIMULATION_PID (端口10502)"

# 等待仿真服务器启动
sleep 2

# 启动交互服务器
echo ""
echo "2. 启动交互服务器..."
python -m interaction.server.main &
INTERACTION_PID=$!
echo "   交互服务器PID: $INTERACTION_PID (WebSocket端口8765)"

# 等待交互服务器启动
sleep 2

# 启动Web UI HTTP服务器
echo ""
echo "3. 启动Web UI HTTP服务器..."
cd interaction/client
python -m http.server 8000 &
HTTP_SERVER_PID=$!
cd - > /dev/null
echo "   HTTP服务器PID: $HTTP_SERVER_PID (端口8000)"

echo ""
echo "=========================================="
echo "✓ 系统启动完成!"
echo "=========================================="
echo ""
echo "服务进程:"
echo "  - 仿真服务器: PID $SIMULATION_PID"
echo "  - 交互服务器: PID $INTERACTION_PID"
echo "  - Web UI服务器: PID $HTTP_SERVER_PID"
echo ""
echo "访问地址:"
echo "  - Web UI:       http://localhost:8000"
echo "  - WebSocket:    ws://localhost:8765"
echo "  - WSL直接访问: http://$WSL_IP:8000"
echo "                  ws://$WSL_IP:8765"
echo ""
echo "网络诊断:"
echo "  - WSL IP: $WSL_IP"
echo "  - localhost转发: $(netstat -tlnp 2>/dev/null | grep -q ':8765' && echo '✓ 正常' || echo '✗ 异常')"
echo ""
echo "按Ctrl+C停止所有服务"
echo "=========================================="

# 设置停止服务函数（trap 移至下方）
stop_all_services() {
    echo ''
    echo '正在停止所有服务...'
    pkill -f 'python -m simulation.main' 2>/dev/null
    pkill -f 'python -m interaction.server.main' 2>/dev/null
    pkill -f 'python -m http.server 8000' 2>/dev/null
    sleep 1
    echo '✓ 所有服务已停止'
    exit
}

# 设置信号处理
trap stop_all_services INT TERM

# 保持运行并监控服务状态
while true; do
    sleep 5
    
    # 检查服务状态
    SIMULATION_RUNNING=0
    INTERACTION_RUNNING=0
    HTTP_RUNNING=0
    
    ps -p $SIMULATION_PID > /dev/null 2>&1 && SIMULATION_RUNNING=1
    ps -p $INTERACTION_PID > /dev/null 2>&1 && INTERACTION_RUNNING=1
    ps -p $HTTP_SERVER_PID > /dev/null 2>&1 && HTTP_RUNNING=1
    
    # 如果任何服务停止，自动重启
    if [ $SIMULATION_RUNNING -eq 0 ]; then
        echo "[警告] 仿真服务器已停止，正在重启..."
        python -m simulation.main &
        SIMULATION_PID=$!
    fi
    
    if [ $INTERACTION_RUNNING -eq 0 ]; then
        echo "[警告] 交互服务器已停止，正在重启..."
        python -m interaction.server.main &
        INTERACTION_PID=$!
    fi
    
    if [ $HTTP_RUNNING -eq 0 ]; then
        echo "[警告] Web UI服务器已停止，正在重启..."
        cd interaction/client
        python -m http.server 8000 &
        HTTP_SERVER_PID=$!
        cd - > /dev/null
    fi
done
