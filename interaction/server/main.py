"""
Interaction Server Main Entry Point
"""

from .gateway import InteractionGateway
from .communication.websocket_server import AsyncWebSocketServer, WebSocketServerRunner
from .communication.modbus_client import ModbusClient
from control.core.control_engine import ControlEngine
from config import communication_params, controller_params
from common.utils.system_logger import get_logger
import numpy as np
import sys
import time

log = get_logger(__name__)


def main():
    """启动交互服务器"""
    log.success("启动交互服务器...")
    
    websocket_server = AsyncWebSocketServer(
        host=communication_params.websocket_host,
        port=communication_params.websocket_port
    )
    
    modbus_client = ModbusClient(
        host=communication_params.modbus_host,
        port=communication_params.modbus_port,
        timeout=communication_params.modbus_timeout,
        unit_id=communication_params.modbus_unit_id
    )
    
    log.info(f"尝试连接到Modbus服务器: {communication_params.modbus_host}:{communication_params.modbus_port}")
    if modbus_client.connect():
        log.success("Modbus客户端连接成功")
    else:
        log.warning("Modbus客户端连接失败，将使用模拟数据")
    
    gateway = InteractionGateway(communication_params.__dict__)

    control_engine = ControlEngine(controller_params.__dict__)
    control_engine.initialize(np.zeros(6))
    gateway.set_control_engine(control_engine)

    websocket_runner = WebSocketServerRunner(websocket_server)
    websocket_server.set_command_handler(gateway.handle_client_command)
    
    gateway.set_modbus_client(modbus_client)
    gateway.set_websocket_server(websocket_server)
    gateway.ws_runner = websocket_runner
    
    log.info(f"启动WebSocket服务器: {communication_params.websocket_host}:{communication_params.websocket_port}")
    websocket_runner.start()
    
    try:
        gateway.start()
        log.success("交互服务器运行中，按Ctrl+C停止")
        log.info(f"WebSocket地址: ws://{communication_params.websocket_host}:{communication_params.websocket_port}")
        log.info(f"Modbus服务器: {communication_params.modbus_host}:{communication_params.modbus_port}")
        
        last_client_count = -1
        while True:
            time.sleep(1)
            
            count = websocket_server.get_client_count()
            if count != last_client_count:
                log.info(f"当前连接的WebSocket客户端: {count}")
                last_client_count = count
            
    except KeyboardInterrupt:
        log.info("停止交互服务器...")
        
        gateway.stop()
        websocket_runner.stop()
        modbus_client.disconnect()
        
        log.success("交互服务器已停止")
        sys.exit(0)


if __name__ == "__main__":
    main()
