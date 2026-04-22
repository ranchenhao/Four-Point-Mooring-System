"""
仿真ModbusTCP服务器
"""

from dataclasses import dataclass
from typing import Dict, Optional
import numpy as np
import threading
import time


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
    
    def __init__(self, config: SimulationConfig, port: int = 502):
        """
        初始化仿真服务器
        
        参数:
            config: 仿真配置
            port: ModbusTCP端口
        """
        self.config = config
        self.port = port
        self.is_running = False
        
        # 仿真状态
        self.current_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.motor_torques = np.zeros(4)
        self.sensor_data = {}
        
        # 仿真引擎线程
        self.simulation_thread = None
        
        # 模拟寄存器
        self.input_registers = {}
        self.holding_registers = {}
        
        print(f"仿真Modbus服务器初始化完成 (端口: {port})")
    
    def start(self) -> None:
        """启动仿真服务器"""
        self.is_running = True
        
        # 启动仿真引擎线程
        self.simulation_thread = threading.Thread(target=self._simulation_loop, daemon=True)
        self.simulation_thread.start()
        
        print("仿真Modbus服务器已启动")
    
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
        
        # 4. 更新输入寄存器
        self._update_input_registers()
    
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
        """读取电机扭矩（从保持寄存器）"""
        # 模拟从寄存器读取
        return self.holding_registers.get('motor_torques', np.zeros(4))
    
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
        """更新输入寄存器"""
        self.input_registers['vessel_state'] = self.current_state.copy()
        self.input_registers['sensor_data'] = self.sensor_data.copy()
    
    def write_motor_torques(self, torques: np.ndarray):
        """写入电机扭矩（模拟）"""
        self.holding_registers['motor_torques'] = torques.copy()
