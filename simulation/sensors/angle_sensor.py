"""
角度传感器模拟
测量绳索的水平方位角和垂直俯仰角
"""

import numpy as np
from typing import Tuple, List
from config.sensor_params import sensor_params
from config.vessel_params import vessel_params
from common.utils.rotation import rotation_matrix_2d
from common.utils.system_logger import get_logger

log = get_logger(__name__)

class AngleSensor:
    """角度传感器类"""
    
    def __init__(self):
        """初始化角度传感器"""
        # 传感器参数
        self.std = sensor_params.angle_std  # 角度噪声标准差 [rad]
        self.positions = sensor_params.angle_positions  # 传感器位置列表
        
        # 绳索模型
        self.anchor_positions = rope_params.anchor_positions
        
        # 船体角位置
        self.corners = vessel_params.corners
        
        log.success("角度传感器初始化完成")
        log.debug(f"传感器数量: {len(self.positions)}")
        log.debug(f"角度噪声标准差: {np.rad2deg(self.std):.2f}°")
    
    def get_measurements(self, state: np.ndarray) -> np.ndarray:
        """
        获取角度测量值（返回8个角度：每角2个）
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            
        返回:
            all_angles: 所有角度数组 [rad] (8个)
        """
        x, y, theta, vx, vy, omega = state
        
        # 获取绳索连接点位置
        connection_points = self._get_connection_points(state)
        
        all_angles = np.zeros(8)  # 4个角 × 2个角度（水平和垂直）
        
        for i in range(4):
            # 绳索向量
            dx = self.anchor_positions[i, 0] - connection_points[i, 0]
            dy = self.anchor_positions[i, 1] - connection_points[i, 1]
            dz = self.anchor_positions[i, 2] - 0.0  # 船体在水面，z=0
            
            # 水平方位角（第2i个）
            true_horizontal = np.arctan2(dy, dx)
            horizontal_noise = np.random.normal(0, self.std)
            all_angles[2*i] = true_horizontal + horizontal_noise
            
            # 垂直俯仰角（第2i+1个）
            horizontal_distance = np.sqrt(dx**2 + dy**2)
            true_vertical = np.arctan2(dz, horizontal_distance)
            vertical_noise = np.random.normal(0, self.std)
            all_angles[2*i + 1] = true_vertical + vertical_noise
        
        return all_angles
    
    def get_unit_vectors_from_angles(self, horizontal_angles: np.ndarray, vertical_angles: np.ndarray) -> np.ndarray:
        """
        从角度测量值计算绳索单位向量
        
        参数:
            horizontal_angles: 水平方位角数组 [rad]
            vertical_angles: 垂直俯仰角数组 [rad]
            
        返回:
            单位向量数组 (4, 3)
        """
        unit_vectors = np.zeros((4, 3))
        
        for i in range(4):
            # 从角度计算单位向量
            cos_h = np.cos(horizontal_angles[i])
            sin_h = np.sin(horizontal_angles[i])
            cos_v = np.cos(vertical_angles[i])
            sin_v = np.sin(vertical_angles[i])
            
            unit_vectors[i] = [
                cos_h * cos_v,
                sin_h * cos_v,
                sin_v
            ]
        
        return unit_vectors
    
    def get_rope_lengths_from_angles(self, horizontal_angles: np.ndarray, vertical_angles: np.ndarray) -> np.ndarray:
        """
        从角度测量值估计绳索长度
        
        参数:
            horizontal_angles: 水平方位角数组 [rad]
            vertical_angles: 垂直俯仰角数组 [rad]
            
        返回:
            绳索长度数组 [m]
        """
        lengths = np.zeros(4)
        
        for i in range(4):
            # 已知的锚点z坐标（水深）
            anchor_z = self.anchor_positions[i, 2]
            
            # 从垂直角度计算距离
            sin_v = np.sin(vertical_angles[i])
            
            if abs(sin_v) > 1e-6:
                # 长度 = 垂直距离 / sin(俯仰角)
                length = abs(anchor_z) / abs(sin_v)
                lengths[i] = length
            else:
                # 接近水平，使用大长度
                lengths[i] = 200.0
        
        return lengths
    
    def validate_measurements(self, horizontal_angles: np.ndarray, vertical_angles: np.ndarray) -> bool:
        """
        验证角度测量值是否合理
        
        参数:
            horizontal_angles: 水平角度数组
            vertical_angles: 垂直角度数组
            
        返回:
            测量值是否有效
        """
        # 检查NaN或无穷大
        if not (np.all(np.isfinite(horizontal_angles)) and np.all(np.isfinite(vertical_angles))):
            return False
        
        # 检查垂直角度范围
        for i in range(4):
            # 垂直角度应该在合理范围内
            if not (-np.pi/2 <= vertical_angles[i] <= np.pi/2):
                return False
        
        # 检查角度变化率（突然的大变化可能是故障）
        if len(horizontal_angles) > 1:
            h_diff = np.abs(np.diff(horizontal_angles))
            v_diff = np.abs(np.diff(vertical_angles))
            
            if np.any(h_diff > np.pi/4) or np.any(v_diff > np.pi/4):
                return False
        
        return True
    
    def _get_connection_points(self, state: np.ndarray) -> np.ndarray:
        """
        获取绳索连接点位置（内部函数）
        
        参数:
            state: 状态向量
            
        返回:
            连接点位置数组 (4, 2)
        """
        x, y, theta, vx, vy, omega = state
        
        # 旋转矩阵
        R = rotation_matrix_2d(theta)
        
        # 计算连接点位置
        connection_points = np.zeros((4, 2))
        for i, corner in enumerate(self.corners):
            # 船体坐标系中的位置
            local_pos = corner
            
            # 旋转到世界坐标系
            world_pos = R @ local_pos
            
            # 平移到绝对位置
            connection_points[i] = [x + world_pos[0], y + world_pos[1]]
        
        return connection_points
    
    def get_measurement_statistics(self, true_state: np.ndarray, num_samples: int = 100) -> dict:
        """
        获取测量统计信息
        
        参数:
            true_state: 真实状态
            num_samples: 采样数量
            
        返回:
            统计信息字典
        """
        horizontal_errors = []
        vertical_errors = []
        
        for _ in range(num_samples):
            # 获取测量
            h_meas, v_meas = self.get_measurements(true_state)
            
            # 计算真实值
            h_true, v_true = self._get_true_angles(true_state)
            
            # 计算误差
            h_error = np.mean(np.abs(h_meas - h_true))
            v_error = np.mean(np.abs(v_meas - v_true))
            
            horizontal_errors.append(h_error)
            vertical_errors.append(v_error)
        
        return {
            'horizontal_error_mean': np.mean(horizontal_errors),
            'horizontal_error_std': np.std(horizontal_errors),
            'horizontal_error_max': np.max(horizontal_errors),
            'vertical_error_mean': np.mean(vertical_errors),
            'vertical_error_std': np.std(vertical_errors),
            'vertical_error_max': np.max(vertical_errors)
        }
    
    def _get_true_angles(self, state: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        计算真实角度值（内部函数）
        
        参数:
            state: 状态向量
            
        返回:
            真实水平和垂直角度数组
        """
        x, y, theta, vx, vy, omega = state
        
        # 获取连接点位置
        connection_points = self._get_connection_points(state)
        
        horizontal_angles = np.zeros(4)
        vertical_angles = np.zeros(4)
        
        for i in range(4):
            # 绳索向量
            dx = self.anchor_positions[i, 0] - connection_points[i, 0]
            dy = self.anchor_positions[i, 1] - connection_points[i, 1]
            dz = self.anchor_positions[i, 2] - 0.0  # 船体在水面，z=0
            
            # 水平方位角
            horizontal_angles[i] = np.arctan2(dy, dx)
            
            # 垂直俯仰角
            horizontal_distance = np.sqrt(dx**2 + dy**2)
            vertical_angles[i] = np.arctan2(dz, horizontal_distance)
        
        return horizontal_angles, vertical_angles

class AngleSensorArray:
    """角度传感器阵列类"""
    
    def __init__(self):
        """初始化角度传感器阵列"""
        self.sensor = AngleSensor()  # 只需要一个传感器实例，因为它处理所有4个角的测量
    
    def get_all_measurements(self, state: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        获取所有角度传感器测量值
        
        参数:
            state: 状态向量
            
        返回:
            all_horizontal_angles: 所有水平角度数组 (4个)
            all_vertical_angles: 所有垂直角度数组 (4个)
        """
        # 使用单个传感器实例获取所有测量
        all_angles = self.sensor.get_measurements(state)
        
        # 分离水平和垂直角度
        horizontal_angles = all_angles[::2]  # 取偶数索引 (0, 2, 4, 6)
        vertical_angles = all_angles[1::2]   # 取奇数索引 (1, 3, 5, 7)
        
        return horizontal_angles, vertical_angles

def test_angle_sensor():
    """测试角度传感器"""
    log.info("=== 角度传感器测试 ===")
    
    angle_sensor = AngleSensor()
    
    test_state = np.array([10.0, 5.0, 0.1, 0.0, 0.0, 0.0])
    
    log.info("测试角度测量:")
    h_angles, v_angles = angle_sensor.get_measurements(test_state)
    log.debug(f"水平角度 (deg): {np.rad2deg(h_angles)}")
    log.debug(f"垂直角度 (deg): {np.rad2deg(v_angles)}")
    
    unit_vectors = angle_sensor.get_unit_vectors_from_angles(h_angles, v_angles)
    log.debug(f"单位向量:\n{unit_vectors}")
    
    lengths = angle_sensor.get_rope_lengths_from_angles(h_angles, v_angles)
    log.debug(f"绳索长度: {lengths}")
    
    log.info("测试测量验证:")
    is_valid = angle_sensor.validate_measurements(h_angles, v_angles)
    log.debug(f"测量有效: {is_valid}")
    
    log.info("测试测量统计:")
    stats = angle_sensor.get_measurement_statistics(test_state, 1000)
    for key, value in stats.items():
        log.debug(f"  {key}: {np.rad2deg(value):.2f}°")

if __name__ == "__main__":
    test_angle_sensor()