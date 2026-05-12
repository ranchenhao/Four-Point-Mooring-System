"""
仿真模块基础测试
"""

import numpy as np
import sys
sys.path.insert(0, '..')

from simulation.modbus_server import SimulationModbusServer, SimulationConfig
from common.utils.system_logger import get_logger

log = get_logger(__name__)


def test_simulation_server():
    """测试仿真服务器"""
    log.info("测试仿真服务器...")
    
    config = SimulationConfig()
    
    server = SimulationModbusServer(config, port=10502)
    
    initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    server.set_initial_state(initial_state)
    
    log.info("执行10步仿真...")
    for i in range(10):
        server.step()
        state = server.get_simulation_state()
        log.debug(f"步进 {i+1}: 状态 = {state['vessel_state']}")
    
    torques = np.array([100.0, 100.0, 100.0, 100.0])
    server.write_motor_torques(torques)
    log.debug(f"写入电机扭矩: {torques}")
    
    sim_state = server.get_simulation_state()
    log.debug(f"仿真状态: {sim_state}")
    
    server.reset_simulation()
    log.info("仿真已重置")
    
    log.success("仿真服务器测试完成!")
    return True


if __name__ == "__main__":
    try:
        test_simulation_server()
        log.success("所有测试通过!")
    except Exception as e:
        log.fatal(f"测试失败: {e}")
        import traceback
        log.error(traceback.format_exc())
        sys.exit(1)
