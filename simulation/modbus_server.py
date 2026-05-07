"""
仿真ModbusTCP服务器
"""

from dataclasses import dataclass
from typing import Dict, Optional
import numpy as np
import threading
import time
import struct
import socket
import selectors


@dataclass
class SimulationConfig:
    """仿真配置"""
    dt: float = 0.1
    vessel_mass: float = 10000.0
    rope_stiffness: float = 1e6
    enable_disturbance: bool = True
    sensor_noise_std: Dict = None
    
    def __post_init__(self):
        if self.sensor_noise_std is None:
            self.sensor_noise_std = {
                'gps': 0.5,
                'imu_omega': 0.01,
                'imu_accel': 0.1,
                'angle': np.deg2rad(0.5),
                'encoder': 0.02
            }


class SimulationModbusServer:
    """
    仿真ModbusTCP服务器
    
    功能：
    - 提供ModbusTCP接口模拟PLC
    - 运行物理仿真引擎
    - 生成传感器数据并注入噪声
    - 接收电机扭矩指令
    """
    
    def __init__(self, config: SimulationConfig, port: int = 5020, host: str = '0.0.0.0'):
        """
        初始化仿真服务器
        
        参数:
            config: 仿真配置
            port: ModbusTCP端口
            host: 监听地址
        """
        self.config = config
        self.port = port
        self.host = host
        self.is_running = False
        
        # 仿真状态
        self.current_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.motor_torques = np.zeros(4)
        self.sensor_data = {}
        
        # 仿真引擎线程
        self.simulation_thread = None
        # Modbus服务器线程
        self.modbus_server_thread = None
        
        print(f"仿真Modbus服务器初始化完成 (端口: {port})")
    
    def start(self) -> None:
        """启动仿真服务器"""
        self.is_running = True
        
        # 启动仿真引擎线程
        self.simulation_thread = threading.Thread(target=self._simulation_loop, daemon=True)
        self.simulation_thread.start()
        
        # 启动ModbusTCP服务器线程
        self.modbus_server_thread = threading.Thread(
            target=self._run_modbus_server, 
            daemon=True
        )
        self.modbus_server_thread.start()
        
        print("仿真Modbus服务器已启动")
    
    def _run_modbus_server(self):
        """运行ModbusTCP服务器（自定义实现）"""
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        
        try:
            server_socket.bind((self.host, self.port))
            server_socket.listen(5)
            print(f"ModbusTCP服务器监听: {self.host}:{self.port}")
            
            while self.is_running:
                try:
                    server_socket.settimeout(1.0)
                    client_socket, addr = server_socket.accept()
                    threading.Thread(
                        target=self._handle_modbus_client,
                        args=(client_socket,),
                        daemon=True
                    ).start()
                except socket.timeout:
                    continue
                except Exception as e:
                    if self.is_running:
                        print(f"Modbus accept error: {e}")
        except Exception as e:
            print(f"ModbusTCP服务器错误: {e}")
        finally:
            server_socket.close()
    
    def _handle_modbus_client(self, client_socket):
        """处理Modbus客户端连接"""
        try:
            client_socket.settimeout(5.0)
            
            while self.is_running:
                try:
                    data = client_socket.recv(1024)
                    if not data:
                        break
                    
                    response = self._process_modbus_request(data)
                    if response:
                        client_socket.sendall(response)
                        
                except socket.timeout:
                    break
                except Exception as e:
                    break
        except Exception as e:
            pass
        finally:
            client_socket.close()
    
    def _process_modbus_request(self, data: bytes) -> bytes:
        """处理Modbus请求"""
        if len(data) < 8:
            return None
        
        try:
            # 解析 Modbus TCP 头
            # [Transaction ID: 2][Protocol: 2][Length: 2][Unit ID: 1][Function: ...]
            transaction_id = struct.unpack('>H', data[0:2])[0]
            length = struct.unpack('>H', data[4:6])[0]
            unit_id = data[6]
            function_code = data[7]
            
            # 读取输入寄存器 (0x04)
            if function_code == 0x04:
                start_addr = struct.unpack('>H', data[8:10])[0]
                quantity = struct.unpack('>H', data[10:12])[0]

                if start_addr == 0:
                    values = self.current_state
                elif start_addr == 6:
                    sd = self.sensor_data
                    values = np.array([
                        float(sd.get('gps_x', 0.0)),
                        float(sd.get('gps_y', 0.0)),
                        float(sd.get('gps_theta', 0.0)),
                        float(sd.get('imu_omega', 0.0)),
                    ], dtype=float)
                elif start_addr == 10:
                    sd = self.sensor_data
                    values = np.array([
                        float(sd.get('imu_accel_x', 0.0)),
                        float(sd.get('imu_accel_y', 0.0)),
                    ], dtype=float)
                elif start_addr == 12:
                    sd = self.sensor_data
                    angles = sd.get('angles')
                    if angles is not None and len(angles) >= quantity:
                        values = np.array(angles[:quantity], dtype=float)
                    else:
                        values = np.zeros(quantity, dtype=float)
                elif start_addr == 20:
                    sd = self.sensor_data
                    rope_lens = sd.get('rope_lengths')
                    if rope_lens is not None and len(rope_lens) >= quantity:
                        values = np.array(rope_lens[:quantity], dtype=float)
                    else:
                        values = np.zeros(quantity, dtype=float)
                else:
                    values = np.array([0.0] * quantity)
                
                # 编码为 float32 (quantity 是请求的浮点数个数，每 float32 需 2 个寄存器)
                values = values[:min(len(values), quantity)]
                registers = self._encode_float32_array(values)
                response = struct.pack('>HHH', transaction_id, 0, 3 + len(registers))
                response += bytes([unit_id, 0x04, len(registers)])
                response += struct.pack('>' + 'H' * len(registers), *registers)
                return response
            elif function_code == 0x10:
                start_addr = struct.unpack('>H', data[8:10])[0]
                quantity = struct.unpack('>H', data[10:12])[0]
                byte_count = data[12]
                
                # 解析扭矩值
                register_data = data[13:13 + byte_count]
                registers = list(struct.unpack('>' + 'H' * (byte_count // 2), register_data))
                torques = self._decode_float32_array(registers[:8])
                
                # 保存到保持寄存器
                if start_addr == 0:
                    self.motor_torques = torques
                
                # 响应
                response = struct.pack('>HHH', transaction_id, 0, 6)
                response += bytes([unit_id, 0x10])
                response += struct.pack('>HH', start_addr, quantity)
                return response
            
            # 读保持寄存器 (0x03)
            elif function_code == 0x03:
                start_addr = struct.unpack('>H', data[8:10])[0]
                quantity = struct.unpack('>H', data[10:12])[0]
                
                # 返回电机扭矩
                registers = self._encode_float32_array(self.motor_torques[:quantity])
                
                response = struct.pack('>HHH', transaction_id, 0, 3 + quantity * 2)
                response += bytes([unit_id, 0x03, quantity * 2])
                response += struct.pack('>' + 'H' * len(registers), *registers)
                return response
            
            # 写单个寄存器 (0x06)
            elif function_code == 0x06:
                addr = struct.unpack('>H', data[8:10])[0]
                value = struct.unpack('>H', data[10:12])[0]
                
                # 保存到保持寄存器
                if addr < 8:
                    self.motor_torques[addr // 2] = float(value)
                
                # 响应 (echo back)
                return data[:12] + struct.pack('>H', value)
            
            return None
            
        except Exception as e:
            print(f"Modbus请求处理错误: {e}")
            return None
    
    def stop(self) -> None:
        """停止仿真服务器"""
        self.is_running = False
        
        if self.simulation_thread:
            self.simulation_thread.join(timeout=2.0)
        
        print("仿真Modbus服务器已停止")
    
    def step(self) -> None:
        """
        执行单步仿真
        
        内部流程：
        1. 读取保持寄存器（电机扭矩）
        2. 计算物理动力学
        3. 生成传感器数据
        4. 更新输入寄存器（传感器数据）
        """
        # 1. 读取电机扭矩
        self.motor_torques = self._read_motor_torques()
        
        # 2. 计算物理动力学（简化）
        self._update_dynamics()
        
        # 3. 生成传感器数据
        self._generate_sensor_data()
    
    def set_initial_state(self, state: np.ndarray) -> None:
        """设置初始状态"""
        self.current_state = state.copy()
        print(f"初始状态设置为: {state}")
    
    def get_simulation_state(self) -> Dict:
        """获取仿真状态"""
        return {
            'vessel_state': self.current_state.copy(),
            'motor_torques': self.motor_torques.copy(),
            'sensor_data': self.sensor_data.copy(),
            'is_running': self.is_running
        }
    
    def reset_simulation(self) -> None:
        """重置仿真"""
        self.current_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.motor_torques = np.zeros(4)
        print("仿真已重置")
    
    def _simulation_loop(self):
        """仿真循环"""
        dt = self.config.dt
        
        while self.is_running:
            self.step()
            time.sleep(dt)
    
    def _read_motor_torques(self) -> np.ndarray:
        """读取电机扭矩（从Modbus保持寄存器）"""
        # 保持寄存器地址0-7 (对应00001-00008): 4个float32电机扭矩
        try:
            simdata = self.holding_registers.simdata[0]
            registers = simdata.values[:8]
            return self._decode_float32_array(registers)
        except Exception:
            return np.zeros(4)
    
    def _update_dynamics(self):
        """更新物理动力学（简化模型）"""
        # 简化的动力学：位置 += 速度 * dt
        x, y, theta, vx, vy, omega = self.current_state
        
        # 简单的积分
        x += vx * self.config.dt
        y += vy * self.config.dt
        theta += omega * self.config.dt
        
        self.current_state = np.array([x, y, theta, vx, vy, omega])
    
    def _generate_sensor_data(self):
        """生成传感器数据"""
        x, y, theta, vx, vy, omega = self.current_state
        noise_std = self.config.sensor_noise_std
        
        # GPS数据（带噪声）
        self.sensor_data['gps_x'] = x + np.random.normal(0, noise_std['gps'])
        self.sensor_data['gps_y'] = y + np.random.normal(0, noise_std['gps'])
        self.sensor_data['gps_theta'] = theta + np.random.normal(0, np.deg2rad(0.1))
        
        # IMU数据（带噪声）
        self.sensor_data['imu_accel_x'] = vx * omega + np.random.normal(0, noise_std['imu_accel'])
        self.sensor_data['imu_accel_y'] = -vy * omega + np.random.normal(0, noise_std['imu_accel'])
        self.sensor_data['imu_omega'] = omega + np.random.normal(0, noise_std['imu_omega'])
        
        # 角度传感器数据（模拟）
        self.sensor_data['angles'] = np.random.normal(0, noise_std['angle'], 8)
        
        # 编码器数据（模拟）
        self.sensor_data['rope_lengths'] = np.array([100.0, 100.0, 100.0, 100.0]) + \
            np.random.normal(0, noise_std['encoder'], 4)
    
    def _update_input_registers(self):
        """更新Modbus输入寄存器"""
        # 船体状态 [x, y, theta, vx, vy, omega] -> 地址40001 (索引0)
        state_regs = self._encode_float32_array(self.current_state)
        
        # 传感器数据 -> 地址40007 (索引6)
        sensor_regs = []
        sensor_regs.extend(self._encode_float32_array([self.sensor_data.get('gps_x', 0.0)]))
        sensor_regs.extend(self._encode_float32_array([self.sensor_data.get('gps_y', 0.0)]))
        sensor_regs.extend(self._encode_float32_array([self.sensor_data.get('gps_theta', 0.0)]))
        sensor_regs.extend(self._encode_float32_array([self.sensor_data.get('imu_omega', 0.0)]))
        
        # 更新Modbus数据块
        simdata = self.input_registers.simdata[0]
        for i, value in enumerate(state_regs):
            simdata.values[i] = value
        
        for i, value in enumerate(sensor_regs):
            simdata.values[6 + i] = value
    
    def _encode_float32_array(self, values) -> list:
        """编码float32为16位寄存器值列表"""
        result = []
        for v in values:
            try:
                bytes_data = struct.pack('>f', float(v))
            except Exception:
                bytes_data = struct.pack('>f', 0.0)
            reg1 = (bytes_data[0] << 8) | bytes_data[1]
            reg2 = (bytes_data[2] << 8) | bytes_data[3]
            result.extend([reg1, reg2])
        return result
    
    def _decode_float32_array(self, registers: list) -> np.ndarray:
        """解码16位寄存器值为float32数组"""
        float_values = []
        for i in range(0, len(registers), 2):
            if i + 1 >= len(registers):
                break
            reg1 = registers[i]
            reg2 = registers[i + 1]
            bytes_data = bytes([(reg1 >> 8) & 0xFF, reg1 & 0xFF, 
                               (reg2 >> 8) & 0xFF, reg2 & 0xFF])
            try:
                value = struct.unpack('>f', bytes_data)[0]
            except Exception:
                value = 0.0
            float_values.append(value)
        return np.array(float_values)
    
    def write_motor_torques(self, torques: np.ndarray):
        """写入电机扭矩（模拟）"""
        self.holding_registers['motor_torques'] = torques.copy()
