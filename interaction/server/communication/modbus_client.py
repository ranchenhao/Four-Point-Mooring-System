"""
ModbusTCP客户端实现
与仿真服务器或真实PLC通信
"""

import logging
import time
from typing import Dict, Optional, List, Tuple
import numpy as np
from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException
from .protocol import ModbusRegisterMap


class ModbusClient:
    """
    ModbusTCP客户端
    
    功能：
    - 连接到ModbusTCP服务器
    - 读取传感器数据（输入寄存器）
    - 写入电机扭矩（保持寄存器）
    - 错误处理和重连
    """
    
    def __init__(self, host: str = 'localhost', port: int = 10502, 
                 timeout: float = 1.0, unit_id: int = 1):
        """
        初始化ModbusTCP客户端
        
        参数:
            host: 服务器地址
            port: ModbusTCP端口
            timeout: 超时时间（秒）
            unit_id: Modbus单元ID
        """
        self.host = host
        self.port = port
        self.timeout = timeout
        self.unit_id = unit_id
        self.client: Optional[ModbusTcpClient] = None
        self.is_connected = False
        self.last_error = None
        self.reconnect_interval = 2.0  # 重连间隔
        
        logging.basicConfig(level=logging.INFO)
        self.logger = logging.getLogger(__name__)
        
        self.logger.info(f"Modbus客户端初始化完成 ({host}:{port})")
    
    def connect(self) -> bool:
        """
        连接到ModbusTCP服务器
        
        返回:
            连接是否成功
        """
        try:
            self.client = ModbusTcpClient(
                host=self.host,
                port=self.port,
                timeout=self.timeout
            )
            
            if self.client.connect():
                self.is_connected = True
                self.last_error = None
                self.logger.info(f"成功连接到Modbus服务器: {self.host}:{self.port}")
                return True
            else:
                self.is_connected = False
                self.last_error = "Connection failed"
                self.logger.error(f"连接Modbus服务器失败: {self.host}:{self.port}")
                return False
                
        except Exception as e:
            self.is_connected = False
            self.last_error = str(e)
            self.logger.error(f"连接Modbus服务器时出错: {e}")
            return False
    
    def disconnect(self):
        """断开连接"""
        if self.client:
            self.client.close()
            self.is_connected = False
            self.logger.info("Modbus客户端已断开连接")
    
    def reconnect(self) -> bool:
        """
        重试连接
        
        返回:
            重连是否成功
        """
        self.disconnect()
        time.sleep(self.reconnect_interval)
        return self.connect()
    
    def ensure_connection(self) -> bool:
        """
        确保连接可用，必要时重连
        
        返回:
            连接是否可用
        """
        if not self.is_connected or not self.client:
            return self.connect()
        
        try:
            return self.client.connected
        except:
            return self.reconnect()
    
    def read_vessel_state(self) -> Optional[np.ndarray]:
        """
        读取船体状态
        
        返回:
            船体状态数组 [x, y, theta, vx, vy, omega] 或 None
        """
        if not self.ensure_connection():
            return None
        
        try:
            response = self.client.read_input_registers(
                address=0,
                count=12
            )
            
            if not response.isError():
                data = response.registers
                state = self._decode_float32_array(data)
                return state
            else:
                self.last_error = response
                self.logger.warning(f"读取船体状态失败: {response}")
                return None
        except Exception as e:
            self.last_error = str(e)
            self.logger.error(f"读取船体状态时出错: {e}")
            return None
    
    def read_sensor_data(self) -> Optional[Dict]:
        """
        读取传感器数据
        
        返回:
            传感器数据字典或None
        """
        if not self.ensure_connection():
            return None
        
        try:
            sensor_data = {}
            
            # 读取船体状态
            vessel_state = self.read_vessel_state()
            if vessel_state is not None:
                sensor_data.update({
                    'gps_x': vessel_state[0],
                    'gps_y': vessel_state[1],
                    'gps_theta': vessel_state[2],
                    'vx': vessel_state[3],
                    'vy': vessel_state[4],
                    'omega': vessel_state[5]
                })
            
            # 读取GPS+IMU数据 (addr=6, 4 floats)
            gps_imu = self._read_input_registers(6, 4)
            if gps_imu is not None:
                sensor_data.update({
                    'gps_x': gps_imu[0],
                    'gps_y': gps_imu[1],
                    'gps_theta': gps_imu[2],
                    'imu_omega': gps_imu[3]
                })
            
            # 读取加速度数据 (addr=10, 2 floats)
            accel_data = self._read_input_registers(10, 2)
            if accel_data is not None:
                sensor_data.update({
                    'imu_accel_x': accel_data[0],
                    'imu_accel_y': accel_data[1]
                })
            
            # 读取角度传感器 (addr=12, 8 floats)
            angles_data = self._read_input_registers(12, 8)
            if angles_data is not None:
                sensor_data['angles'] = angles_data
            
            # 读取编码器数据 (addr=20, 4 floats)
            encoder_data = self._read_input_registers(20, 4)
            if encoder_data is not None:
                sensor_data['rope_lengths'] = encoder_data
            
            return sensor_data
            
        except Exception as e:
            import traceback
            traceback.print_exc()
            self.last_error = str(e)
            self.logger.error(f"读取传感器数据时出错: {e}")
            return None
    
    def _read_input_registers(self, address: int, float_count: int) -> Optional[np.ndarray]:
        """读取输入寄存器
        
        参数:
            address: 起始地址
            float_count: 要读取的float32数量（自动转换为寄存器数量）
        """
        register_count = float_count * 2
        try:
            response = self.client.read_input_registers(
                address=address,
                count=register_count
            )
            if not response.isError():
                regs = response.registers
                vals = self._decode_float32_array(regs)
                return vals
            return None
        except Exception:
            return None
    
    def write_motor_torques(self, torques: np.ndarray) -> bool:
        """
        写入电机扭矩
        
        参数:
            torques: 扭矩数组 [T1, T2, T3, T4]
            
        返回:
            写入是否成功
        """
        if not self.ensure_connection():
            return False
        
        try:
            reg_start, reg_end = ModbusRegisterMap.get_motor_torque_regs()
            
            # 编码float32数组为16位寄存器值
            encoded = self._encode_float32_array(torques)
            
            response = self.client.write_registers(
                address=reg_start - 1,  # Modbus使用0-based地址
                values=encoded
            )
            
            if not response.isError():
                self.logger.debug(f"写入电机扭矩: {torques}")
                return True
            else:
                self.last_error = response
                self.logger.warning(f"写入电机扭矩失败: {response}")
                return False
                
        except Exception as e:
            self.last_error = str(e)
            self.logger.error(f"写入电机扭矩时出错: {e}")
            return False
    
    def write_control_mode(self, mode: int) -> bool:
        """
        写入控制模式
        
        参数:
            mode: 控制模式 (0=MANUAL, 1=AUTO)
            
        返回:
            写入是否成功
        """
        if not self.ensure_connection():
            return False
        
        try:
            response = self.client.write_register(
                address=ModbusRegisterMap.REG_CONTROL_MODE - 1,  # Modbus使用0-based地址
                value=mode
            )
            
            if not response.isError():
                self.logger.debug(f"写入控制模式: {mode}")
                return True
            else:
                self.last_error = response
                self.logger.warning(f"写入控制模式失败: {response}")
                return False
                
        except Exception as e:
            self.last_error = str(e)
            self.logger.error(f"写入控制模式时出错: {e}")
            return False
    
    def _encode_float32_array(self, float_array: np.ndarray) -> List[int]:
        """
        编码float32数组为16位寄存器值列表
        
        参数:
            float_array: float32数组
            
        返回:
            16位寄存器值列表
        """
        encoded = []
        for value in float_array:
            import struct
            bytes_data = struct.pack('>f', float(value))  # 大端序
            reg1 = (bytes_data[0] << 8) | bytes_data[1]
            reg2 = (bytes_data[2] << 8) | bytes_data[3]
            encoded.extend([reg1, reg2])
        return encoded
    
    def _decode_float32_array(self, registers: List[int]) -> np.ndarray:
        """
        解码16位寄存器值为float32数组
        
        参数:
            registers: 16位寄存器值列表
            
        返回:
            float32数组
        """
        import struct
        float_values = []
        
        for i in range(0, len(registers), 2):
            reg1 = registers[i]
            reg2 = registers[i + 1] if i + 1 < len(registers) else 0
            
            bytes_data = [
                (reg1 >> 8) & 0xFF,
                reg1 & 0xFF,
                (reg2 >> 8) & 0xFF,
                reg2 & 0xFF
            ]
            
            value = struct.unpack('>f', bytes(bytes_data))[0]
            float_values.append(value)
        
        return np.array(float_values)
    
    def get_status(self) -> Dict:
        """
        获取客户端状态
        
        返回:
            状态字典
        """
        return {
            'is_connected': self.is_connected,
            'host': self.host,
            'port': self.port,
            'last_error': self.last_error
        }
    
    def test_connection(self) -> bool:
        """
        测试连接
        
        返回:
            连接是否可用
        """
        if not self.ensure_connection():
            return False
        
        try:
            response = self.client.read_holding_registers(
                address=0,
                count=1
            )
            return not response.isError()
        except Exception as e:
            self.logger.error(f"连接测试失败: {e}")
            return False