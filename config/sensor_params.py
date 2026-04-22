"""
传感器参数配置
"""

import numpy as np


class SensorParams:
    """传感器参数"""
    def __init__(self):
        # GPS参数
        self.gps_std = 0.5
        self.gps_antenna_separation = 26.9
        self.gps_positions = np.array([
            [-self.gps_antenna_separation/2, 0],
            [self.gps_antenna_separation/2, 0]
        ])
        
        # IMU参数
        self.imu_omega_std = 0.01
        self.imu_accel_std = 0.1
        self.imu_bias_std = 0.001
        
        # 角度传感器参数
        self.angle_std = np.deg2rad(0.5)
        self.angle_positions = [
            (-1, -1, 'horizontal'),
            (-1, -1, 'vertical'),
            (1, -1, 'horizontal'),
            (1, -1, 'vertical'),
            (-1, 1, 'horizontal'),
            (-1, 1, 'vertical'),
            (1, 1, 'horizontal'),
            (1, 1, 'vertical')
        ]
        
        # 编码器参数
        self.encoder_std = 0.02


sensor_params = SensorParams()
