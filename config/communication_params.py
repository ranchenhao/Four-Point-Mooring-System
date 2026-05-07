"""
通信参数配置
"""


class CommunicationParams:
    """通信参数"""
    def __init__(self):
        # WebSocket参数
        self.websocket_host = '0.0.0.0'
        self.websocket_port = 8765
        self.websocket_timeout = 5.0
        
        # ModbusTCP参数
        self.modbus_host = 'localhost'
        self.modbus_port = 10502
        self.modbus_timeout = 1.0
        self.modbus_unit_id = 1
        
        # 控制循环参数
        self.control_frequency = 10.0  # Hz
        self.state_push_frequency = 1.0  # Hz
        
        # 数据库参数
        self.database_path = 'data/supply_platform.db'
        self.db_table_sensor = 'sensor_data'
        self.db_table_control = 'control_output'


communication_params = CommunicationParams()
