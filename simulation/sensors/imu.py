"""
IMU传感器模拟
测量角速度、加速度等惯性导航数据
"""

import numpy as np
from typing import Tuple
from config.sensor_params import sensor_params
from config.vessel_params import vessel_params
from common.utils.rotation import rotation_matrix_2d
from common.utils.system_logger import get_logger

log = get_logger(__name__)

class IMUSensor:
    """IMU传感器类"""
    
    def __init__(self):
        """初始化IMU传感器"""
        # 传感器参数
        self.omega_std = sensor_params.imu_omega_std  # 角速度噪声标准差 [rad/s]
        self.accel_std = sensor_params.imu_accel_std  # 加速度噪声标准差 [m/s²]
        self.bias_std = sensor_params.imu_bias_std   # 陀螺零偏噪声标准差 [rad/s]
        
        # 陀螺零偏
        self.gyro_bias = np.random.normal(0, self.bias_std, 1)[0]
        
        # 重力加速度
        self.g = 9.81  # [m/s²]
        
        log.success("IMU传感器初始化完成")
        log.debug(f"角速度噪声: {self.omega_std} rad/s")
        log.debug(f"加速度噪声: {self.accel_std} m/s²")
        log.debug(f"陀螺零偏: {self.gyro_bias:.6f} rad/s")
    
    def get_measurements(self, state: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        获取IMU测量值
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            
        返回:
            acceleration: 加速度测量 [ax, ay]（船体系）
            angular_velocity: 角速度测量 [ωθ]
        """
        x, y, theta, vx, vy, omega = state
        
        # 真实的角速度
        true_omega = omega
        
        # 真实的加速度（船体系）
        # 假设船体系坐标系，x向前，y向右
        true_acceleration = np.array([vx * omega, -vy * omega])  # 向心加速度
        
        # 添加测量噪声
        accel_noise = np.random.normal(0, self.accel_std, 2)
        omega_noise = np.random.normal(0, self.omega_std, 1)[0]
        
        # 测量值
        acceleration = true_acceleration + accel_noise
        angular_velocity = true_omega + omega_noise + self.gyro_bias
        
        return acceleration, angular_velocity
    
    def get_acceleration_world(self, state: np.ndarray) -> np.ndarray:
        """
        获取世界坐标系加速度测量
        
        参数:
            state: 状态向量
            
        返回:
            世界坐标系加速度测量 [ax, ay]
        """
        accel_body, _ = self.get_measurements(state)
        
        # 转换到世界坐标系
        x, y, theta, vx, vy, omega = state
        R = rotation_matrix_2d(theta)
        
        accel_world = R @ accel_body
        
        return accel_world
    
    def update_gyro_bias(self, dt: float):
        """
        更新陀螺零偏（随机游走模型）
        
        参数:
            dt: 时间步长
        """
        # 零偏随机游走
        bias_noise = np.random.normal(0, self.bias_std * np.sqrt(dt), 1)[0]
        self.gyro_bias += bias_noise
    
    def get_bias_estimate(self) -> float:
        """
        获取零偏估计
        
        返回:
            零偏估计值
        """
        return self.gyro_bias
    
    def compensate_bias(self, angular_velocity: float) -> float:
        """
        补偿零偏
        
        参数:
            angular_velocity: 原始角速度测量
            
        返回:
            补偿后的角速度
        """
        return angular_velocity - self.gyro_bias
    
    def validate_measurements(self, acceleration: np.ndarray, angular_velocity: float) -> bool:
        """
        验证IMU测量值是否合理
        
        参数:
            acceleration: 加速度测量
            angular_velocity: 角速度测量
            
        返回:
            测量值是否有效
        """
        # 检查是否有NaN或无穷大
        if not (np.all(np.isfinite(acceleration)) and np.isfinite(angular_velocity)):
            return False
        
        # 检查加速度范围
        accel_magnitude = np.linalg.norm(acceleration)
        if accel_magnitude > 10.0:  # 合理的加速度范围
            return False
        
        # 检查角速度范围
        if abs(angular_velocity) > 2.0:  # 合理的角速度范围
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
        accel_errors = []
        omega_errors = []
        
        for _ in range(num_samples):
            # 获取测量
            accel_meas, omega_meas = self.get_measurements(true_state)
            
            # 计算真实值
            x, y, theta, vx, vy, omega = true_state
            true_accel = np.array([vx * omega, -vy * omega])
            true_omega = omega
            
            # 计算误差
            accel_error = np.linalg.norm(accel_meas - true_accel)
            omega_error = abs(omega_meas - true_omega)
            
            accel_errors.append(accel_error)
            omega_errors.append(omega_error)
        
        return {
            'accel_error_mean': np.mean(accel_errors),
            'accel_error_std': np.std(accel_errors),
            'accel_error_max': np.max(accel_errors),
            'omega_error_mean': np.mean(omega_errors),
            'omega_error_std': np.std(omega_errors),
            'omega_error_max': np.max(omega_errors),
            'current_bias': self.gyro_bias
        }

def test_imu_sensor():
    """测试IMU传感器"""
    log.info("=== IMU传感器测试 ===")
    
    imu = IMUSensor()
    
    test_state = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.1])
    
    log.info("测试IMU测量:")
    accel, omega = imu.get_measurements(test_state)
    log.debug(f"加速度(船体系): {accel}")
    log.debug(f"角速度: {omega:.4f} rad/s")
    
    accel_world = imu.get_acceleration_world(test_state)
    log.debug(f"加速度(世界系): {accel_world}")
    
    log.info("测试零偏补偿:")
    compensated_omega = imu.compensate_bias(omega)
    log.debug(f"原始角速度: {omega:.4f}")
    log.debug(f"补偿后角速度: {compensated_omega:.4f}")
    
    log.info("测试测量验证:")
    is_valid = imu.validate_measurements(accel, omega)
    log.debug(f"测量有效: {is_valid}")
    
    log.info("测试零偏更新:")
    log.debug(f"更新前零偏: {imu.gyro_bias:.6f}")
    imu.update_gyro_bias(0.1)
    log.debug(f"更新后零偏: {imu.gyro_bias:.6f}")
    
    log.info("测试测量统计:")
    stats = imu.get_measurement_statistics(test_state, 1000)
    for key, value in stats.items():
        log.debug(f"  {key}: {value:.4f}")

if __name__ == "__main__":
    test_imu_sensor()