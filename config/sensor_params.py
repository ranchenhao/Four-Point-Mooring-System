"""
传感器参数配置
"""

import numpy as np


class SensorParams:
    """传感器参数"""
    def __init__(self):
        self._init_gps()
        self._init_imu()
        self._init_angle()
        self._init_encoder()
        self._init_estimation()

    def _init_gps(self):
        """GPS参数"""
        self.gps_std = 0.05
        self.gps_antenna_separation = 26.9
        self.gps_positions = np.array([
            [-self.gps_antenna_separation/2, 0],
            [self.gps_antenna_separation/2, 0]
        ])

    def _init_imu(self):
        """IMU参数"""
        self.imu_omega_std = 0.01
        self.imu_accel_std = 0.1
        self.imu_bias_std = 0.001

    def _init_angle(self):
        """角度传感器参数"""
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

    def _init_encoder(self):
        """编码器参数"""
        self.encoder_std = 0.02

    def _init_estimation(self):
        """状态估计参数"""
        self.ema_alpha = 0.3

        self.kalman_process_factor = 0.1
        self.kalman_initial_cov = 1.0

        self.ukf_alpha = 1e-3
        self.ukf_beta = 2.0
        self.ukf_kappa = 0.0

        self.eskf_P0 = np.diag([
            1.0, 1.0, np.deg2rad(1.0),
            0.5, 0.5, np.deg2rad(0.5), np.deg2rad(0.01)
        ])
        self.eskf_Q = np.diag([
            0.01, 0.01, np.deg2rad(0.01),
            0.1, 0.1, np.deg2rad(0.01), np.deg2rad(0.001)
        ])
        self.eskf_R_gps = np.diag([
            0.5**2, 0.5**2, np.deg2rad(0.1)**2
        ])


sensor_params = SensorParams()
