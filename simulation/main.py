"""
Simulation Server Main Entry Point
"""

from .modbus_server import SimulationModbusServer, SimulationConfig
import sys


def main():
    """启动仿真服务器"""
    print("启动仿真服务器...")
    
    # 初始化仿真配置
    config = SimulationConfig()
    
    # 初始化仿真服务器
    server = SimulationModbusServer(config, port=10502)
    
    # 设置初始状态
    import numpy as np
    initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    server.set_initial_state(initial_state)
    
    # 启动服务器
    try:
        server.start()
        print("仿真服务器运行中，按Ctrl+C停止")
        
        # 保持运行
        while True:
            pass
            
    except KeyboardInterrupt:
        print("\n停止仿真服务器...")
        server.stop()
        print("仿真服务器已停止")
        sys.exit(0)


if __name__ == "__main__":
    main()
