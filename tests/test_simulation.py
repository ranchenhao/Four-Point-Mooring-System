"""
仿真模块基础测试
"""

import numpy as np
import sys
sys.path.insert(0, '..')

from simulation.modbus_server import SimulationModbusServer, SimulationConfig


def test_simulation_server():
    """测试仿真服务器"""
    print("测试仿真服务器...")
    
    # 初始化仿真配置
    config = SimulationConfig()
    
    # 初始化仿真服务器
    server = SimulationModbusServer(config, port=10502)
    
    # 设置初始状态
    initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    server.set_initial_state(initial_state)
    
    # 测试仿真步进
    print("执行10步仿真...")
    for i in range(10):
        server.step()
        state = server.get_simulation_state()
        print(f"步进 {i+1}: 状态 = {state['vessel_state']}")
    
    # 测试写入电机扭矩
    torques = np.array([100.0, 100.0, 100.0, 100.0])
    server.write_motor_torques(torques)
    print(f"写入电机扭矩: {torques}")
    
    # 获取仿真状态
    sim_state = server.get_simulation_state()
    print(f"仿真状态: {sim_state}")
    
    # 测试重置
    server.reset_simulation()
    print("仿真已重置")
    
    print("仿真服务器测试完成!")
    return True


if __name__ == "__main__":
    try:
        test_simulation_server()
        print("\n所有测试通过!")
    except Exception as e:
        print(f"\n测试失败: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
