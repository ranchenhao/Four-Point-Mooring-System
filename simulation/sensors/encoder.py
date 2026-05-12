"""
编码器传感器模拟
测量绞车绳索实际长度
"""

import numpy as np
from typing import List
from config.sensor_params import sensor_params
from config.vessel_params import vessel_params
from common.utils.rotation import rotation_matrix_2d
from common.dynamics.rope_model import RopeModel
from common.utils.system_logger import get_logger

log = get_logger(__name__)

class EncoderSensor:
    """编码器传感器类"""
    
    def __init__(self):
        """初始化编码器传感器"""
        # 传感器参数
        self.std = sensor_params.encoder_std  # 绳长测量噪声标准差 [m]
        
        # 绳索参数
        self.anchor_positions = rope_params.anchor_positions
        self.initial_lengths = rope_params.initial_lengths
        
        # 船体参数
        self.corners = vessel_params.corners
        
        # 绳索模型
        self.rope_model = RopeModel()
        
        log.success("编码器传感器初始化完成")
        log.debug(f"绳长测量噪声: {self.std}m")
        log.debug(f"初始绳长: {self.initial_lengths}")
    
    def get_measurements(self, state: np.ndarray) -> np.ndarray:
        """
        获取绳索长度测量值
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            
        返回:
            绳索长度测量数组 [m]
        """
        # 计算真实绳长
        true_lengths = self._calculate_true_lengths(state)
        
        # 添加测量噪声
        noise = np.random.normal(0, self.std, 4)
        measured_lengths = true_lengths + noise
        
        return measured_lengths
    
    def _calculate_true_lengths(self, state: np.ndarray) -> np.ndarray:
        """
        计算真实绳索长度（内部函数）
        
        参数:
            state: 状态向量
            
        返回:
            真实绳索长度数组
        """
        return self.rope_model.calculate_rope_lengths(state)
    
    def get_length_change(self, state: np.ndarray, previous_state: np.ndarray) -> np.ndarray:
        """
        获取绳索长度变化
        
        参数:
            state: 当前状态
            previous_state: 前一状态
            
        返回:
            绳索长度变化数组 [m]
        """
        current_lengths = self.get_measurements(state)
        previous_lengths = self.get_measurements(previous_state)
        
        return current_lengths - previous_lengths
    
    def get_length_velocity(self, state: np.ndarray, previous_state: np.ndarray, dt: float) -> np.ndarray:
        """
        获取绳索长度变化速度
        
        参数:
            state: 当前状态
            previous_state: 前一状态
            dt: 时间步长
            
        返回:
            绳索长度变化速度数组 [m/s]
        """
        length_change = self.get_length_change(state, previous_state)
        length_velocity = length_change / dt
        
        return length_velocity
    
    def validate_measurements(self, lengths: np.ndarray) -> bool:
        """
        验证绳长测量值是否合理
        
        参数:
            lengths: 绳索长度数组
            
        返回:
            测量值是否有效
        """
        # 检查NaN或无穷大
        if not np.all(np.isfinite(lengths)):
            return False
        
        # 检查长度范围
        min_length = 10.0  # 最小合理长度 [m]
        max_length = 150.0  # 最大合理长度 [m]
        
        if np.any((lengths < min_length) | (lengths > max_length)):
            return False
        
        # 检查长度变化率（突然的大变化可能是故障）
        length_mean = np.mean(lengths)
        if np.any(np.abs(lengths - length_mean) > 20.0):  # 超过平均长度20m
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
        length_errors = []
        
        for _ in range(num_samples):
            # 获取测量
            measured_lengths = self.get_measurements(true_state)
            
            # 计算真实值
            true_lengths = self._calculate_true_lengths(true_state)
            
            # 计算误差
            length_error = np.mean(np.abs(measured_lengths - true_lengths))
            length_errors.append(length_error)
        
        return {
            'length_error_mean': np.mean(length_errors),
            'length_error_std': np.std(length_errors),
            'length_error_max': np.max(length_errors)
        }
    
    def calibrate_initial_length(self, state: np.ndarray) -> np.ndarray:
        """
        校准初始绳长
        
        参数:
            state: 初始状态
            
        返回:
            校准后的初始绳长
        """
        # 在初始状态测量绳长
        measured_lengths = self.get_measurements(state)
        
        # 更新初始绳长
        self.initial_lengths = measured_lengths
        
        return measured_lengths
    
    def get_rope_tension_estimate(self, lengths: np.ndarray, stiffness: float) -> np.ndarray:
        """
        根据绳长估计张力
        
        参数:
            lengths: 绳索长度测量
            stiffness: 绳索刚度 [N/m]
            
        返回:
            张力估计数组 [N]
        """
        # 张力 = 刚度 * (当前长度 - 初始长度)
        tensions = stiffness * (lengths - self.initial_lengths)
        
        # 确保张力非负
        tensions = np.maximum(tensions, 0.0)
        
        return tensions
    
    def detect_rope_breakage(self, lengths: np.ndarray, threshold: float = 5.0) -> np.ndarray:
        """
        检测绳索断裂
        
        参数:
            lengths: 绳索长度数组
            threshold: 断裂检测阈值 [m]
            
        返回:
            绳索断裂状态数组（1表示断裂）
        """
        # 绳索长度突然显著增加可能是断裂
        length_change = np.abs(lengths - self.initial_lengths)
        breakage_status = (length_change > threshold).astype(int)
        
        return breakage_status

class EncoderArray:
    """编码器阵列类"""
    
    def __init__(self):
        """初始化编码器阵列"""
        self.encoder = EncoderSensor()  # 只需要一个编码器实例
    
    def get_all_measurements(self, state: np.ndarray) -> np.ndarray:
        """
        获取所有编码器测量值
        
        参数:
            state: 状态向量
            
        返回:
            所有绳索长度测量数组
        """
        # 使用单个编码器实例获取所有测量
        return self.encoder.get_measurements(state)

def test_encoder_sensor():
    """测试编码器传感器"""
    log.info("=== 编码器传感器测试 ===")
    
    encoder = EncoderSensor()
    
    test_state = np.array([10.0, 5.0, 0.1, 0.0, 0.0, 0.0])
    previous_state = np.array([9.9, 4.9, 0.1, 0.0, 0.0, 0.0])
    
    log.info("测试绳长测量:")
    lengths = encoder.get_measurements(test_state)
    log.debug(f"绳索长度: {lengths}")
    
    log.info("测试长度变化:")
    length_change = encoder.get_length_change(test_state, previous_state)
    log.debug(f"绳索长度变化: {length_change}")
    
    log.info("测试长度速度:")
    length_velocity = encoder.get_length_velocity(test_state, previous_state, 0.1)
    log.debug(f"绳索长度速度: {length_velocity}")
    
    log.info("测试测量验证:")
    is_valid = encoder.validate_measurements(lengths)
    log.debug(f"测量有效: {is_valid}")
    
    log.info("测试张力估计:")
    stiffness = 1e6
    tension_estimates = encoder.get_rope_tension_estimate(lengths, stiffness)
    log.debug(f"张力估计: {tension_estimates}")
    
    log.info("测试断裂检测:")
    breakage_status = encoder.detect_rope_breakage(lengths)
    log.debug(f"绳索断裂状态: {breakage_status}")
    
    log.info("测试测量统计:")
    stats = encoder.get_measurement_statistics(test_state, 1000)
    for key, value in stats.items():
        log.debug(f"  {key}: {value:.4f}")

if __name__ == "__main__":
    test_encoder_sensor()