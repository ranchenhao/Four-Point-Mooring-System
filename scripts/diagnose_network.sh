#!/bin/bash

echo "=========================================="
echo "海洋船舶3-DOF定位控制系统 - 网络诊断"
echo "=========================================="
echo ""

# 1. 检查WSL版本
echo "1. WSL版本检查:"
uname -r | grep -q "microsoft-standard-WSL2"
if [ $? -eq 0 ]; then
    echo "   ✓ WSL2环境"
    wsl.exe --version 2>/dev/null | head -1 || echo "   WSL2 (版本检测失败)"
else
    echo "   ✗ 非WSL2环境，可能有网络问题"
fi
echo ""

# 2. 网络接口检查
echo "2. 网络接口检查:"
ip addr show eth0 2>/dev/null | grep "inet " | awk '{print "   ✓ eth0: " $2}'
ip addr show 2>/dev/null | grep "inet 127.0.0.1" > /dev/null && echo "   ✓ localhost: 127.0.0.1"
echo ""

# 3. IP地址信息
echo "3. IP地址信息:"
WSL_IP=$(hostname -I | awk '{print $1}')
echo "   WSL IP地址: $WSL_IP"
echo "   本地地址: 127.0.0.1"
echo ""

# 4. 端口占用检查
echo "4. 端口占用检查:"

check_port() {
    local port=$1
    local name=$2
    local service=$3

    if lsof -i :$port 2>/dev/null | grep -q LISTEN; then
        local pid=$(lsof -i :$port 2>/dev/null | grep LISTEN | awk '{print $2}' | head -1)
        echo "   ✓ $name ($port): 正常 (PID: $pid)"
        return 0
    else
        echo "   ✗ $name ($port): 未运行"
        return 1
    fi
}

PORT_8000_OK=0
PORT_8765_OK=0
PORT_502_OK=0

check_port 8000 "Web UI服务器" "HTTP" && PORT_8000_OK=1
check_port 8765 "WebSocket服务器" "WS" && PORT_8765_OK=1
check_port 10502 "仿真服务器" "ModbusTCP" && PORT_502_OK=1
echo ""

# 5. 进程检查
echo "5. 进程状态检查:"
ps aux | grep -v grep | grep "python -m simulation.main" > /dev/null && echo "   ✓ 仿真服务器进程运行中" || echo "   ✗ 仿真服务器进程未运行"
ps aux | grep -v grep | grep "python -m interaction.server.main" > /dev/null && echo "   ✓ 交互服务器进程运行中" || echo "   ✗ 交互服务器进程未运行"
ps aux | grep -v grep | grep "http.server 8000" > /dev/null && echo "   ✓ Web UI HTTP服务器运行中" || echo "   ✗ Web UI HTTP服务器未运行"
echo ""

# 6. 连通性测试
echo "6. 连通性测试:"

# 测试本地连接
echo "   测试 localhost:8000..."
if curl -s -o /dev/null -w "%{http_code}" http://localhost:8000 2>/dev/null | grep -q "200"; then
    echo "   ✓ localhost:8000 可访问"
else
    echo "   ✗ localhost:8000 不可访问"
fi

echo "   测试 localhost:8765..."
if timeout 2 bash -c "echo > /dev/tcp/localhost/8765" 2>/dev/null; then
    echo "   ✓ localhost:8765 可访问"
else
    echo "   ✗ localhost:8765 不可访问"
fi

# 测试WSL IP连接
if [ -n "$WSL_IP" ]; then
    echo "   测试 $WSL_IP:8000..."
    if curl -s -o /dev/null -w "%{http_code}" http://$WSL_IP:8000 2>/dev/null | grep -q "200"; then
        echo "   ✓ $WSL_IP:8000 可访问"
    else
        echo "   ✗ $WSL_IP:8000 不可访问"
    fi
fi
echo ""

# 7. 防火墙检查
echo "7. 防火墙状态:"
if command -v ufw > /dev/null 2>&1; then
    ufw status | grep -q "Status: active" && echo "   UFW防火墙: 启用" || echo "   UFW防火墙: 禁用"
else
    echo "   UFW防火墙: 未安装"
fi
echo ""

# 8. 服务日志检查
echo "8. 最近错误日志:"
echo "   交互服务器日志:"
ls -lt /tmp/supply_platform*.log 2>/dev/null | head -1 | while read file; do
    if [ -f "$file" ]; then
        echo "   日志文件: $file"
        echo "   最近5条日志:"
        tail -5 "$file" | sed 's/^/     /'
    fi
done
if [ ! -f /tmp/supply_platform*.log ]; then
    echo "   无日志文件"
fi
echo ""

# 9. 综合评估
echo "=========================================="
echo "综合评估:"
echo "=========================================="

if [ $PORT_8000_OK -eq 1 ] && [ $PORT_8765_OK -eq 1 ] && [ $PORT_502_OK -eq 1 ]; then
    echo "✓ 所有服务运行正常"
    echo ""
    echo "访问地址:"
    echo "  - Web UI:       http://localhost:8000"
    echo "  - WebSocket:    ws://localhost:8765"
    echo "  - WSL直接访问: http://$WSL_IP:8000"
    echo "                  ws://$WSL_IP:8765"
    echo ""
    echo "现在可以在Windows浏览器中访问: http://localhost:8000"
else
    echo "✗ 服务状态异常，请检查:"
    [ $PORT_502_OK -eq 0 ] && echo "  - 仿真服务器未运行"
    [ $PORT_8765_OK -eq 0 ] && echo "  - 交互服务器未运行"
    [ $PORT_8000_OK -eq 0 ] && echo "  - Web UI服务器未运行"
    echo ""
    echo "建议操作:"
    echo "  1. 运行 bash scripts/start_server.sh 启动服务"
    echo "  2. 或运行 scripts/start_server.bat (Windows)"
fi

echo "=========================================="