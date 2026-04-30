"""
Interaction Server Main Entry Point
"""

from .gateway import InteractionGateway
from .communication.websocket_server import AsyncWebSocketServer, WebSocketServerRunner
from .communication.modbus_client import ModbusClient
from config import communication_params, controller_params
import sys
import time


def main():
    """启动交互服务器"""
    print("启动交互服务器...")
    
    # 初始化WebSocket服务器
    websocket_server = AsyncWebSocketServer(
        host=communication_params.websocket_host,
        port=communication_params.websocket_port
    )
    
    # 初始化Modbus客户端
    modbus_client = ModbusClient(
        host=communication_params.modbus_host,
        port=communication_params.modbus_port,
        timeout=communication_params.modbus_timeout,
        unit_id=communication_params.modbus_unit_id
    )
    
    # 尝试连接Modbus客户端
    print(f"尝试连接到Modbus服务器: {communication_params.modbus_host}:{communication_params.modbus_port}")
    if modbus_client.connect():
        print("Modbus客户端连接成功")
    else:
        print("Modbus客户端连接失败，将使用模拟数据")
    
    # 初始化网关
    gateway = InteractionGateway(communication_params.__dict__)
    
    # 设置WebSocket服务器
    websocket_runner = WebSocketServerRunner(websocket_server)
    websocket_server.set_command_handler(gateway.handle_client_command)
    
    # 设置Modbus客户端
    gateway.set_modbus_client(modbus_client)
    
    # 设置WebSocket服务器到网关
    gateway.set_websocket_server(websocket_server)
    gateway.ws_runner = websocket_runner
    
    # 启动WebSocket服务器
    print(f"启动WebSocket服务器: {communication_params.websocket_host}:{communication_params.websocket_port}")
    websocket_runner.start()
    
    # 启动网关
    try:
        gateway.start()
        print("交互服务器运行中，按Ctrl+C停止")
        print(f"WebSocket地址: ws://{communication_params.websocket_host}:{communication_params.websocket_port}")
        print(f"Modbus服务器: {communication_params.modbus_host}:{communication_params.modbus_port}")
        
        # 保持运行
        last_client_count = -1
        while True:
            time.sleep(1)
            
            count = websocket_server.get_client_count()
            if count != last_client_count:
                print(f"当前连接的WebSocket客户端: {count}")
                last_client_count = count
            
    except KeyboardInterrupt:
        print("\n停止交互服务器...")
        
        # 停止网关
        gateway.stop()
        
        # 停止WebSocket服务器
        websocket_runner.stop()
        
        # 断开Modbus连接
        modbus_client.disconnect()
        
        print("交互服务器已停止")
        sys.exit(0)


if __name__ == "__main__":
    main()
