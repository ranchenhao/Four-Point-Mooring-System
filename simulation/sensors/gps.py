"""
GPS传感器模拟
双天线GPS系统，用于解算船体中心位置和航向
"""

import numpy as np
from typing import Tuple
from config.sensor_params import sensor_params
from config.vessel_params import vessel_params
from common.utils.rotation import rotation_matrix_2d
from common.utils.system_logger import get_logger

log = get_logger(__name__)

class GPSSensor:
    """GPS传感器类"""
    
    def __init__(self):
        """初始化GPS传感器"""
        # 传感器参数
        self.std = sensor_params.gps_std  # 位置噪声标准差 [m]
        self.antenna_separation = sensor_params.gps_antenna_separation  # 天线间距 [m]
        self.antenna_positions = sensor_params.gps_positions  # 天线位置（船体系）
        
        # 船体参数
        self.length = vessel_params.length
        self.width = vessel_params.width
        
        log.success("GPS传感器初始化完成")
        log.debug(f"天线间距: {self.antenna_separation}m")
        log.debug(f"位置噪声标准差: {self.std}m")
    
    def get_measurements(self, state: np.ndarray) -> Tuple[np.ndarray, np.ndarray, float]:
        """
        获取GPS测量值
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            
        返回:
            antenna1_pos: 天线1世界坐标系位置
            antenna2_pos: 天线2世界坐标系位置
            heading: 航向角 [rad]
        """
        x, y, theta, vx, vy, omega = state
        
        # 旋转矩阵
        R = rotation_matrix_2d(theta)
        
        # 计算天线在世界坐标系中的位置
        antenna1_world = np.array([x, y]) + R @ self.antenna_positions[0]
        antenna2_world = np.array([x, y]) + R @ self.antenna_positions[1]
        
        # 添加测量噪声
        noise1 = np.random.normal(0, self.std, 2)
        noise2 = np.random.normal(0, self.std, 2)
        
        antenna1_measured = antenna1_world + noise1
        antenna2_measured = antenna2_world + noise2
        
        # 计算航向角
        heading_vector = antenna2_measured - antenna1_measured
        heading = np.arctan2(heading_vector[1], heading_vector[0])
        
        return antenna1_measured, antenna2_measured, heading
    
    def get_center_position(self, state: np.ndarray) -> np.ndarray:
        """
        获取船体中心位置测量
        
        参数:
            state: 状态向量
            
        返回:
            中心位置测量 [x, y]
        """
        x, y, theta, vx, vy, omega = state
        
        # 添加测量噪声
        noise = np.random.normal(0, self.std, 2)
        
        # 中心位置测量
        center_measured = np.array([x, y]) + noise
        
        return center_measured
    
    def get_heading(self, state: np.ndarray) -> float:
        """
        获取航向角测量
        
        参数:
            state: 状态向量
            
        返回:
            航向角测量 [rad]
        """
        _, _, heading = self.get_measurements(state)
        return heading
    
    def validate_measurements(self, antenna1_pos: np.ndarray, antenna2_pos: np.ndarray) -> bool:
        """
        验证GPS测量值是否合理
        
        参数:
            antenna1_pos: 天线1位置
            antenna2_pos: 天线2位置
            
        返回:
            测量值是否有效
        """
        # 检查距离是否合理
        distance = np.linalg.norm(antenna2_pos - antenna1_pos)
        expected_distance = self.antenna_separation
        
        # 允许一定的误差范围
        if abs(distance - expected_distance) > 5 * self.std:
            return False
        
        # 检查是否有NaN或无穷大
        if not (np.all(np.isfinite(antenna1_pos)) and np.all(np.isfinite(antenna2_pos))):
            return False
        
        return True
    
    def get_measurement_statistics(self, true_state: np.ndarray, num_samples: int = 100) -> dict:
        """
        获取测量统计信息
        
        参数:
            true_state: 真实状态
            num_samples: 采样数量
            
        返回:
            统计信息字典
        """
        position_errors = []
        heading_errors = []
        
        for _ in range(num_samples):
            # 获取测量
            antenna1_meas, antenna2_meas, heading_meas = self.get_measurements(true_state)
            
            # 计算真实值
            x, y, theta = true_state[:3]
            
            # 计算误差
            center_meas = (antenna1_meas + antenna2_meas) / 2
            position_error = np.linalg.norm(center_meas - np.array([x, y]))
            heading_error = abs(heading_meas - theta)
            
            # 处理航向角环绕
            heading_error = min(heading_error, 2*np.pi - heading_error)
            
            position_errors.append(position_error)
            heading_errors.append(heading_error)
        
        return {
            'position_error_mean': np.mean(position_errors),
            'position_error_std': np.std(position_errors),
            'position_error_max': np.max(position_errors),
            'heading_error_mean': np.mean(heading_errors),
            'heading_error_std': np.std(heading_errors),
            'heading_error_max': np.max(heading_errors)
        }

def test_gps_sensor():
    """测试GPS传感器"""
    log.info("=== GPS传感器测试 ===")
    
    gps = GPSSensor()
    
    test_state = np.array([10.0, 5.0, np.pi/4, 0.1, 0.2, 0.0])
    
    log.info("测试GPS测量:")
    antenna1, antenna2, heading = gps.get_measurements(test_state)
    log.debug(f"天线1位置: {antenna1}")
    log.debug(f"天线2位置: {antenna2}")
    log.debug(f"航向角: {np.rad2deg(heading):.2f}°")
    
    center_pos = gps.get_center_position(test_state)
    log.debug(f"中心位置: {center_pos}")
    
    log.info("测试测量验证:")
    is_valid = gps.validate_measurements(antenna1, antenna2)
    log.debug(f"测量有效: {is_valid}")
    
    log.info("测试测量统计:")
    stats = gps.get_measurement_statistics(test_state, 1000)
    for key, value in stats.items():
        log.debug(f"  {key}: {value:.4f}")

if __name__ == "__main__":
    test_gps_sensor()