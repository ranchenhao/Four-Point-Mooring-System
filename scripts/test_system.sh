#!/bin/bash

# 测试脚本 - 验证所有启动和诊断功能

echo "=========================================="
echo "系统功能测试脚本"
echo "=========================================="
echo ""

# 测试1: 检查脚本文件存在性
echo "测试1: 检查脚本文件存在性..."
SCRIPTS_OK=true

for script in scripts/start_server.sh scripts/diagnose_network.sh; do
    if [ -f "$script" ]; then
        echo "  ✓ $script"
    else
        echo "  ✗ $script 不存在"
        SCRIPTS_OK=false
    fi
done

if [ "$SCRIPTS_OK" = true ]; then
    echo "  ✓ 所有Linux脚本存在"
else
    echo "  ✗ 部分脚本缺失"
    exit 1
fi
echo ""

# 测试2: 检查Windows批处理文件
echo "测试2: 检查Windows批处理文件..."
BATCH_OK=true

for batch in scripts/start_server.bat scripts/stop_server.bat scripts/quick_start.bat scripts/diagnose_network.bat; do
    if [ -f "$batch" ]; then
        echo "  ✓ $batch"
    else
        echo "  ✗ $batch 不存在"
        BATCH_OK=false
    fi
done

if [ "$BATCH_OK" = true ]; then
    echo "  ✓ 所有Windows批处理文件存在"
else
    echo "  ✗ 部分批处理文件缺失"
    exit 1
fi
echo ""

# 测试3: 检查脚本可执行权限
echo "测试3: 检查脚本可执行权限..."
PERM_OK=true

for script in scripts/start_server.sh scripts/diagnose_network.sh; do
    if [ -x "$script" ]; then
        echo "  ✓ $script 可执行"
    else
        echo "  ✗ $script 不可执行"
        PERM_OK=false
    fi
done

if [ "$PERM_OK" = true ]; then
    echo "  ✓ 所有脚本具有可执行权限"
else
    echo "  ✗ 部分脚本缺少可执行权限"
    echo "  运行: chmod +x scripts/*.sh"
fi
echo ""

# 测试4: 检查Web UI文件
echo "测试4: 检查Web UI文件..."
WEB_OK=true

if [ -f "interaction/client/index.html" ]; then
    echo "  ✓ interaction/client/index.html"
else
    echo "  ✗ interaction/client/index.html 不存在"
    WEB_OK=false
fi

if [ -f "interaction/client/js/websocket_client.js" ]; then
    echo "  ✓ interaction/client/js/websocket_client.js"
else
    echo "  ✗ interaction/client/js/websocket_client.js 不存在"
    WEB_OK=false
fi

if [ "$WEB_OK" = true ]; then
    echo "  ✓ Web UI文件完整"
else
    echo "  ✗ Web UI文件不完整"
fi
echo ""

# 测试5: 检查配置文件
echo "测试5: 检查配置文件..."
CONFIG_OK=true

if [ -f "config/communication_params.py" ]; then
    echo "  ✓ config/communication_params.py"
else
    echo "  ✗ config/communication_params.py 不存在"
    CONFIG_OK=false
fi

if [ "$CONFIG_OK" = true ]; then
    echo "  ✓ 配置文件完整"
else
    echo "  ✗ 配置文件缺失"
fi
echo ""

# 测试6: 测试诊断脚本
echo "测试6: 测试诊断脚本功能..."
if bash scripts/diagnose_network.sh > /tmp/diag_test.log 2>&1; then
    echo "  ✓ 诊断脚本运行成功"
    echo "  诊断结果概要:"
    grep -E "(✓|✗)" /tmp/diag_test.log | head -10 | sed 's/^/    /'
else
    echo "  ✗ 诊断脚本运行失败"
fi
echo ""

# 测试7: 检查端口
echo "测试7: 检查端口占用..."
PORTS_8000=$(lsof -i :8000 2>/dev/null | grep LISTEN | wc -l)
PORTS_8765=$(lsof -i :8765 2>/dev/null | grep LISTEN | wc -l)
PORTS_502=$(lsof -i :10502 2>/dev/null | grep LISTEN | wc -l)

echo "  端口 8000: $PORTS_8000 个进程监听"
echo "  端口 8765: $PORTS_8765 个进程监听"
echo "  端口 10502:  $PORTS_502 个进程监听"

if [ $PORTS_8000 -eq 0 ] && [ $PORTS_8765 -eq 0 ] && [ $PORTS_502 -eq 0 ]; then
    echo "  ✓ 所有端口空闲，可以启动服务"
else
    echo "  ⚠ 部分端口被占用，可能需要先停止现有服务"
fi
echo ""

# 测试8: 检查Python依赖
echo "测试8: 检查Python依赖..."
DEPS_OK=true

python -c "import numpy" 2>/dev/null && echo "  ✓ numpy" || (echo "  ✗ numpy" && DEPS_OK=false)
python -c "import scipy" 2>/dev/null && echo "  ✓ scipy" || (echo "  ✗ scipy" && DEPS_OK=false)
python -c "import websockets" 2>/dev/null && echo "  ✓ websockets" || (echo "  ✗ websockets" && DEPS_OK=false)
python -c "import pymodbus" 2>/dev/null && echo "  ✓ pymodbus" || (echo "  ✗ pymodbus" && DEPS_OK=false)

if [ "$DEPS_OK" = true ]; then
    echo "  ✓ 所有Python依赖已安装"
else
    echo "  ✗ 部分Python依赖缺失"
    echo "  运行: pip install numpy scipy websockets pymodbus"
fi
echo ""

# 总结
echo "=========================================="
echo "测试总结"
echo "=========================================="

if [ "$SCRIPTS_OK" = true ] && [ "$BATCH_OK" = true ] && [ "$WEB_OK" = true ] && [ "$CONFIG_OK" = true ] && [ "$DEPS_OK" = true ]; then
    echo "✓ 所有测试通过！"
    echo ""
    echo "系统已准备就绪，可以启动："
    echo "  Linux/WSL: bash scripts/start_server.sh"
    echo "  Windows:   scripts\\start_server.bat"
    echo ""
    echo "启动后访问: http://localhost:8000"
else
    echo "✗ 部分测试失败，请检查上述错误信息"
    echo ""
    echo "建议操作："
    [ "$PERM_OK" = false ] && echo "  1. 运行: chmod +x scripts/*.sh"
    [ "$DEPS_OK" = false ] && echo "  2. 安装依赖: pip install numpy scipy websockets pymodbus"
    [ $PORTS_8000 -ne 0 ] && echo "  3. 停止占用端口的服务或使用其他端口"
fi

echo "=========================================="