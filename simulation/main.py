"""
Simulation Server Main Entry Point
"""

from .modbus_server import SimulationModbusServer, SimulationConfig
from common.utils.system_logger import get_logger
import sys

log = get_logger(__name__)


def main():
    """启动仿真服务器"""
    log.success("启动仿真服务器...")
    
    config = SimulationConfig()
    
    server = SimulationModbusServer(config, port=10502)
    
    import numpy as np
    initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    server.set_initial_state(initial_state)
    
    try:
        server.start()
        log.success("仿真服务器运行中，按Ctrl+C停止")
        
        while True:
            pass
            
    except KeyboardInterrupt:
        log.info("停止仿真服务器...")
        server.stop()
        log.success("仿真服务器已停止")
        sys.exit(0)


if __name__ == "__main__":
    main()
