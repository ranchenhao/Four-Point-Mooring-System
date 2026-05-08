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
from common.logger import get_logger
from config.vessel_params import VesselParams
from config.sensor_params import SensorParams
from common.dynamics.rope_model import RopeModel
from common.dynamics.vessel_model import VesselDynamics

log = get_logger(__name__)


@dataclass
class SimulationConfig:
    """仿真配置"""
    dt: float = 0.1
    enable_disturbance: bool = True
    vessel_params: VesselParams = None
    sensor_params: SensorParams = None
    
    def __post_init__(self):
        if self.vessel_params is None:
            self.vessel_params = VesselParams()
        if self.sensor_params is None:
            self.sensor_params = SensorParams()
    
    @property
    def vessel_mass(self) -> float:
        return self.vessel_params.mass
    
    @property
    def rope_stiffness(self) -> float:
        return self.vessel_params.rope_stiffness
    
    @property
    def sensor_noise_std(self) -> Dict:
        return {
            'gps': self.sensor_params.gps_std,
            'imu_omega': self.sensor_params.imu_omega_std,
            'imu_accel': self.sensor_params.imu_accel_std,
            'angle': self.sensor_params.angle_std,
            'encoder': self.sensor_params.encoder_std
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
    
    def __init__(self, config: SimulationConfig, port: int = 10502, host: str = '0.0.0.0'):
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

        self._state_lock = threading.Lock()
        self.current_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.motor_torques = np.zeros(4)
        self.sensor_data = {}

        self.simulation_thread = None
        self.modbus_server_thread = None

        self.rope_model = RopeModel(config.vessel_params, dt=config.dt)
        self.vessel_dynamics = VesselDynamics(config.vessel_params, rope_model=self.rope_model)
        self.last_tensions = None

        log.success(f"仿真Modbus服务器初始化完成 (端口: {port})")
    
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
        
        log.success("仿真Modbus服务器已启动")
    
    def _run_modbus_server(self):
        """运行ModbusTCP服务器（自定义实现）"""
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        
        try:
            server_socket.bind((self.host, self.port))
            server_socket.listen(5)
            log.info(f"ModbusTCP服务器监听: {self.host}:{self.port}")
            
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
                        log.error(f"Modbus accept error: {e}")
        except Exception as e:
            log.error(f"ModbusTCP服务器错误: {e}")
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

                float_count = quantity // 2 if quantity >= 2 else 1
                
                with self._state_lock:
                    if start_addr == 0:
                        values = self.current_state.copy()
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
                        if angles is not None and len(angles) >= float_count:
                            values = np.array(angles[:float_count], dtype=float)
                        else:
                            values = np.zeros(float_count, dtype=float)
                    elif start_addr == 20:
                        sd = self.sensor_data
                        rope_lens = sd.get('rope_lengths')
                        if rope_lens is not None and len(rope_lens) >= float_count:
                            values = np.array(rope_lens[:float_count], dtype=float)
                        else:
                            values = np.zeros(float_count, dtype=float)
                    else:
                        values = np.array([0.0] * float_count)
                
                # 编码为 float32
                registers = self._encode_float32_array(values)
                byte_count = len(registers) * 2
                response = struct.pack('>HHH', transaction_id, 0, 3 + byte_count)
                response += bytes([unit_id, 0x04, byte_count])
                response += struct.pack('>' + 'H' * len(registers), *registers)
                return response
            elif function_code == 0x10:
                start_addr = struct.unpack('>H', data[8:10])[0]
                quantity = struct.unpack('>H', data[10:12])[0]
                byte_count = data[12]
                
                # 解析扭矩值
                register_data = data[13:13 + byte_count]
                registers = list(struct.unpack('>' + 'H' * (byte_count // 2), register_data))
                torques = self._decode_float32_array(registers)
                
                with self._state_lock:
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
                
                float_count = min(quantity // 2, len(self.motor_torques))
                with self._state_lock:
                    registers = self._encode_float32_array(self.motor_torques[:float_count])
                
                response = struct.pack('>HHH', transaction_id, 0, 3 + len(registers) * 2)
                response += bytes([unit_id, 0x03, len(registers) * 2])
                response += struct.pack('>' + 'H' * len(registers), *registers)
                return response
            
            # 写单个寄存器 (0x06)
            elif function_code == 0x06:
                addr = struct.unpack('>H', data[8:10])[0]
                value = struct.unpack('>H', data[10:12])[0]
                
                with self._state_lock:
                    if addr < 8:
                        self.motor_torques[addr // 2] = float(value)
                
                # 响应 (echo back)
                return data[:12] + struct.pack('>H', value)
            
            return None
            
        except Exception as e:
            log.error(f"Modbus请求处理错误: {e}")
            return None
    
    def stop(self) -> None:
        """停止仿真服务器"""
        self.is_running = False
        
        if self.simulation_thread:
            self.simulation_thread.join(timeout=2.0)
        
        log.info("仿真Modbus服务器已停止")
    
    def step(self) -> None:
        with self._state_lock:
            self._update_dynamics()
            self._generate_sensor_data()
    
    def set_initial_state(self, state: np.ndarray) -> None:
        """设置初始状态"""
        with self._state_lock:
            self.current_state = state.copy()
        log.info(f"初始状态设置为: {state}")
    
    def get_simulation_state(self) -> Dict:
        with self._state_lock:
            return {
                'vessel_state': self.current_state.copy(),
                'motor_torques': self.motor_torques.copy(),
                'sensor_data': self.sensor_data.copy(),
                'is_running': self.is_running
            }
    
    def reset_simulation(self) -> None:
        """重置仿真"""
        with self._state_lock:
            self.current_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            self.motor_torques = np.zeros(4)
        log.info("仿真已重置")
    
    def _simulation_loop(self):
        """仿真循环"""
        dt = self.config.dt
        
        while self.is_running:
            self.step()
            time.sleep(dt)
    
    def _read_motor_torques(self) -> np.ndarray:
        with self._state_lock:
            return self.motor_torques.copy()
    
    def _update_dynamics(self):
        """更新物理动力学"""
        torques = self.motor_torques.copy()

        rope_tensions = self.rope_model.compute_tensions_from_torques(
            torques, self.current_state, self.last_tensions
        )
        self.last_tensions = rope_tensions.copy()

        disturbances = np.zeros(3)
        control_input = np.zeros(3)

        self.current_state = self.vessel_dynamics.integrate_step(
            self.current_state, rope_tensions, disturbances, control_input,
            self.config.dt, 'rk4'
        )

        # log.debug(f"Dynamics updated: state={self.current_state[:3]}, tensions={rope_tensions}")
    
    def _generate_sensor_data(self):
        """生成传感器数据"""
        x, y, theta, vx, vy, omega = self.current_state
        noise_std = self.config.sensor_noise_std

        self.sensor_data['gps_x'] = x + np.random.normal(0, noise_std['gps'])
        self.sensor_data['gps_y'] = y + np.random.normal(0, noise_std['gps'])
        self.sensor_data['gps_theta'] = theta + np.random.normal(0, np.deg2rad(0.1))

        self.sensor_data['imu_accel_x'] = vx * omega + np.random.normal(0, noise_std['imu_accel'])
        self.sensor_data['imu_accel_y'] = -vy * omega + np.random.normal(0, noise_std['imu_accel'])
        self.sensor_data['imu_omega'] = omega + np.random.normal(0, noise_std['imu_omega'])

        h_angles, v_angles = self.rope_model.calculate_rope_angles(self.current_state)
        raw_angles = np.concatenate([h_angles, v_angles])
        self.sensor_data['angles'] = raw_angles + np.random.normal(0, noise_std['angle'], 8)

        rope_lengths = self.rope_model.calculate_rope_lengths(self.current_state)
        self.sensor_data['rope_lengths'] = rope_lengths + np.random.normal(0, noise_std['encoder'], 4)
    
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
    

