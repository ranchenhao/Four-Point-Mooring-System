"""
环境模块 - 环境扰动模拟
模拟风、浪、流等环境扰动对船体的影响
"""

import numpy as np
from typing import Tuple
from config.params import vessel_params, simulation_params
from common.logger import get_logger

log = get_logger(__name__)

class EnvironmentDisturbance:
    """环境扰动模拟类"""
    
    def __init__(self):
        """初始化环境扰动"""
        self.dt = simulation_params.dt
        
        # 风力参数
        self.wind_force_std = simulation_params.wind_force_std
        self.wind_direction_std = np.deg2rad(10.0)  # 风向标准差
        self.wind_time_constant = 10.0  # 风力时间常数 [s]
        
        # 波浪力参数
        self.wave_force_std = simulation_params.wave_force_std
        self.wave_frequency = 0.3  # 波浪频率 [Hz]
        self.wave_phase = 0.0
        
        # 水流力参数
        self.current_force_std = simulation_params.current_force_std
        self.current_direction_std = np.deg2rad(5.0)  # 水流方向标准差
        self.current_time_constant = 30.0  # 水流时间常数 [s]
        
        # 初始化扰动状态
        self.wind_force = np.zeros(2)  # [Fx, Fy]
        self.wind_direction = 0.0
        self.current_force = np.zeros(2)  # [Fx, Fy]
        self.current_direction = 0.0
        self.wave_force = np.zeros(2)  # [Fx, Fy]
        
        log.success("环境扰动参数初始化完成")
    
    def update_disturbance(self, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        更新环境扰动
        
        参数:
            t: 当前时间 [s]
            
        返回:
            wind_force: 风力 [Fx, Fy]
            wave_force: 波浪力 [Fx, Fy]  
            current_force: 水流力 [Fx, Fy]
        """
        # 更新风力（低频扰动，带时间常数）
        wind_target = self.generate_wind_target()
        self.wind_force += (wind_target - self.wind_force) * self.dt / self.wind_time_constant
        
        # 更新水流力（更低的频率）
        current_target = self.generate_current_target()
        self.current_force += (current_target - self.current_force) * self.dt / self.current_time_constant
        
        # 更新波浪力（高频正弦扰动）
        self.wave_force = self.generate_wave_force(t)
        
        return self.wind_force, self.wave_force, self.current_force
    
    def generate_wind_target(self) -> np.ndarray:
        """生成风力目标值"""
        # 基础风向（随机）
        self.wind_direction += np.random.normal(0, self.wind_direction_std)
        
        # 基础风力大小
        wind_magnitude = np.random.normal(0, self.wind_force_std)
        
        # 计算风力分量
        wind_force = wind_magnitude * np.array([
            np.cos(self.wind_direction),
            np.sin(self.wind_direction)
        ])
        
        return wind_force
    
    def generate_current_target(self) -> np.ndarray:
        """生成水流力目标值"""
        # 基础流向（缓慢变化）
        self.current_direction += np.random.normal(0, self.current_direction_std * 0.1)
        
        # 基础水流大小
        current_magnitude = np.random.normal(0, self.current_force_std)
        
        # 计算水流力分量
        current_force = current_magnitude * np.array([
            np.cos(self.current_direction),
            np.sin(self.current_direction)
        ])
        
        return current_force
    
    def generate_wave_force(self, t: float) -> np.ndarray:
        """生成波浪力（高频正弦）"""
        # 更新波浪相位
        self.wave_phase += 2 * np.pi * self.wave_frequency * self.dt
        
        # 波浪力大小
        wave_magnitude = self.wave_force_std * np.sin(self.wave_phase)
        
        # 波浪力方向（随机变化）
        wave_direction = np.random.uniform(0, 2*np.pi)
        
        # 计算波浪力分量
        wave_force = wave_magnitude * np.array([
            np.cos(wave_direction),
            np.sin(wave_direction)
        ])
        
        return wave_force
    
    def get_total_disturbance(self, t: float) -> np.ndarray:
        """
        获取总扰动力和力矩
        
        参数:
            t: 当前时间 [s]
            
        返回:
            total_disturbance: 总扰动 [Fx, Fy, Mz]
        """
        wind_force, wave_force, current_force = self.update_disturbance(t)
        
        # 总扰动力
        total_force = wind_force + wave_force + current_force
        
        # 扰动力矩（假设作用点在船体中心，力矩为零）
        # 可以根据实际作用点位置计算力矩
        total_moment = 0.0
        
        # 返回组合的扰动向量
        return np.array([total_force[0], total_force[1], total_moment])
        
        return total_force, total_moment
    
    def get_disturbance_statistics(self, times: np.ndarray) -> dict:
        """
        获取扰动力统计信息
        
        参数:
            times: 时间数组 [s]
            
        返回:
            统计信息字典
        """
        wind_forces = []
        wave_forces = []
        current_forces = []
        
        for t in times:
            wind_force, wave_force, current_force = self.update_disturbance(t)
            wind_forces.append(np.linalg.norm(wind_force))
            wave_forces.append(np.linalg.norm(wave_force))
            current_forces.append(np.linalg.norm(current_force))
        
        return {
            'wind_max': max(wind_forces),
            'wind_mean': np.mean(wind_forces),
            'wind_std': np.std(wind_forces),
            'wave_max': max(wave_forces),
            'wave_mean': np.mean(wave_forces),
            'wave_std': np.std(wave_forces),
            'current_max': max(current_forces),
            'current_mean': np.mean(current_forces),
            'current_std': np.std(current_forces)
        }

def test_environment_disturbance():
    """测试环境扰动模拟"""
    log.info("=== 环境扰动模拟测试 ===")
    
    env = EnvironmentDisturbance()
    
    times = np.linspace(0, 60, 600)
    
    log.info("测试扰动统计:")
    stats = env.get_disturbance_statistics(times)
    
    for key, value in stats.items():
        log.debug(f"  {key}: {value:.2f}")

if __name__ == "__main__":
    test_environment_disturbance()