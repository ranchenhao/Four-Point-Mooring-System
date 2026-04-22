#!/bin/bash

echo "启动海洋船舶3-DOF定位控制系统"

# 创建数据目录
mkdir -p data

# 启动仿真服务器
echo "启动仿真服务器..."
cd simulation
python main.py &
SIMULATION_PID=$!
cd ..

# 等待仿真服务器启动
sleep 2

# 启动交互服务器
echo "启动交互服务器..."
cd interaction/server
python main.py &
INTERACTION_PID=$!
cd ..

echo "系统启动完成!"
echo "仿真服务器PID: $SIMULATION_PID"
echo "交互服务器PID: $INTERACTION_PID"
echo "Web UI: http://localhost:8765"
echo "按Ctrl+C停止所有服务"

# 等待用户中断
trap "kill $SIMULATION_PID $INTERACTION_PID; exit" INT TERM

while true; do
    sleep 1
done
