"""
误差状态卡尔曼滤波器（ESKF）
用于船体三自由度运动的状态估计
"""

import numpy as np
from typing import Tuple, Dict
from ..utils.rotation import rotation_matrix_2d, wrap_angle
from common.logger import get_logger

log = get_logger(__name__)

class ESKF:
    """误差状态卡尔曼滤波器类"""
    
    def __init__(self, params: Dict = None):
        """
        初始化ESKF
        
        参数:
            params: 滤波器参数字典
        """
        # 状态向量维度
        self.nx = 6  # 状态维度 [x, y, theta, vx, vy, omega]
        self.nerr = 7  # 误差状态维度 [δx, δy, δθ, δvx, δvy, δωθ, δb_g]
        self.nz = 3   # 观测维度 [x, y, theta]
        
        # 默认UKF参数
        default_params = {
            'alpha': 1e-3,
            'beta': 2.0,
            'kappa': 0.0,
            'P0': np.diag([
                1.0, 1.0, np.deg2rad(1.0),
                0.5, 0.5, np.deg2rad(0.5), np.deg2rad(0.01)
            ]),
            'Q': np.diag([
                0.01, 0.01, np.deg2rad(0.01),
                0.1, 0.1, np.deg2rad(0.01), np.deg2rad(0.001)
            ]),
            'R_gps': np.diag([
                0.5**2, 0.5**2, np.deg2rad(0.1)**2
            ]),
            'M11': 11000.0,
            'M22': 11500.0,
            'M33': 520833.33
        }
        
        if params is not None:
            default_params.update(params)
        
        # UKF参数
        self.alpha = default_params['alpha']
        self.beta = default_params['beta']
        self.kappa = default_params['kappa']
        
        # 初始状态
        self.x_est = np.zeros(self.nx)  # 估计状态
        self.P = default_params['P0'].copy()   # 误差协方差
        self.x_err = np.zeros(self.nerr)  # 误差状态
        self.b_g = 0.0  # 陀螺零偏估计
        
        # 过程噪声
        self.Q = default_params['Q'].copy()
        
        # 观测噪声
        self.R_gps = default_params['R_gps'].copy()
        
        # 质量（用于动力学计算）
        self.M11 = default_params['M11']
        self.M22 = default_params['M22']
        self.M33 = default_params['M33']
        
        log.success("ESKF初始化完成")
        log.debug(f"状态维度: {self.nx}")
        log.debug(f"误差状态维度: {self.nerr}")
        log.debug(f"观测维度: {self.nz}")
    
    def initialize(self, initial_state: np.ndarray, params: Dict = None):
        """
        初始化滤波器
        
        参数:
            initial_state: 初始状态向量
            params: 可选的滤波器参数
        """
        self.x_est = initial_state.copy()
        
        if params is not None and 'P0' in params:
            self.P = params['P0'].copy()
        else:
            self.P = np.diag([
                1.0, 1.0, np.deg2rad(1.0),
                0.5, 0.5, np.deg2rad(0.5), np.deg2rad(0.01)
            ])
        
        self.x_err = np.zeros(self.nerr)
        self.b_g = 0.0
        
        log.info(f"ESKF初始化，初始状态: {initial_state}")
    
    def predict(self, imu_measurement: np.ndarray, dt: float):
        """
        预测步骤
        
        参数:
            imu_measurement: IMU测量 [ax, ay, omega]
            dt: 时间步长
        """
        ax, ay, omega = imu_measurement
        
        # 误差状态转移矩阵（线性化）
        F = self._compute_error_transition_matrix(dt, omega)
        
        # 预测误差状态
        self.x_err = F @ self.x_err
        
        # 预测误差协方差
        self.P = F @ self.P @ F.T + self.Q
        
        # 更新估计状态
        self.x_est = self._propagate_state(self.x_est, imu_measurement, dt)
        
        # 重置误差状态
        self.x_err = np.zeros(self.nerr)
        
        # 更新陀螺零偏
        self.b_g += self.x_err[6]  # 零偏误差
        
        # 限幅误差状态
        self._limit_error_state()
    
    def update_gps(self, gps_measurement: np.ndarray):
        """
        GPS观测更新
        
        参数:
            gps_measurement: GPS测量 [x, y, theta]
        """
        z_meas = gps_measurement
        z_pred = self.x_est[:3]  # 预测观测
        
        # 观测矩阵
        H = np.zeros((self.nz, self.nerr))
        H[0, 0] = 1.0  # x观测
        H[1, 1] = 1.0  # y观测
        H[2, 2] = 1.0  # theta观测
        
        # 计算卡尔曼增益
        S = H @ self.P @ H.T + self.R_gps
        K = self.P @ H.T @ np.linalg.inv(S)
        
        # 计算残差
        y = z_meas - z_pred
        
        # 处理角度环绕
        y[2] = wrap_angle(y[2])
        
        # 更新误差状态
        self.x_err = self.x_err + K @ y
        
        # 更新误差协方差
        I = np.eye(self.nerr)
        self.P = (I - K @ H) @ self.P
        
        # 更新估计状态（只使用前6个误差状态）
        self.x_est = self.x_est + self.x_err[:6]
        
        # 重置误差状态
        self.x_err = np.zeros(self.nerr)
        
        # 更新陀螺零偏
        self.b_g += self.x_err[6]
        
        # 限幅误差状态
        self._limit_error_state()
    
    def _compute_error_transition_matrix(self, dt: float, omega: float) -> np.ndarray:
        """
        计算误差状态转移矩阵
        
        参数:
            dt: 时间步长
            omega: 角速度
            
        返回:
            误差状态转移矩阵
        """
        F = np.eye(self.nerr)
        
        # 位置误差传播
        F[0, 3] = dt  # δx影响ẋ
        F[1, 4] = dt  # δy影响ẏ
        
        # 姿态误差传播
        F[2, 2] = 1.0  # δθ保持
        F[2, 5] = dt   # δωθ影响θ
        
        # 速度误差传播（考虑科里奥利效应）
        F[3, 2] = -dt * self.x_est[4]  # δθ影响vx
        F[3, 5] = dt * self.x_est[1]   # δωθ影响vx
        F[4, 2] = dt * self.x_est[3]   # δθ影响vy
        F[4, 5] = -dt * self.x_est[0]  # δωθ影响vy
        
        # 角速度误差传播
        F[5, 5] = 1.0  # δωθ保持
        
        # 陀螺零偏误差传播
        F[6, 6] = 1.0  # δb_g保持
        
        return F
    
    def _propagate_state(self, state: np.ndarray, imu_measurement: np.ndarray, dt: float) -> np.ndarray:
        """
        状态传播
        
        参数:
            state: 当前状态
            imu_measurement: IMU测量
            dt: 时间步长
            
        返回:
            更新后的状态
        """
        x, y, theta, vx, vy, omega = state
        ax, ay, omega_meas = imu_measurement
        
        # 使用补偿后的角速度
        omega_compensated = omega_meas - self.b_g
        
        # 状态传播
        new_state = np.array([
            x + vx * dt,
            y + vy * dt,
            theta + omega_compensated * dt,
            vx + ax * dt,
            vy + ay * dt,
            omega_compensated
        ])
        
        # 处理角度环绕
        new_state[2] = wrap_angle(new_state[2])
        
        return new_state
    
    def _limit_error_state(self):
        """限制误差状态范围"""
        # 位置误差限制
        self.x_err[0] = np.clip(self.x_err[0], -1.0, 1.0)  # ±1m
        self.x_err[1] = np.clip(self.x_err[1], -1.0, 1.0)  # ±1m
        
        # 姿态误差限制
        self.x_err[2] = wrap_angle(self.x_err[2])  # 角度环绕
        
        # 速度误差限制
        self.x_err[3] = np.clip(self.x_err[3], -2.0, 2.0)  # ±2m/s
        self.x_err[4] = np.clip(self.x_err[4], -2.0, 2.0)  # ±2m/s
        self.x_err[5] = np.clip(self.x_err[5], -0.1, 0.1)  # ±0.1 rad/s
        
        # 零偏误差限制
        self.x_err[6] = np.clip(self.x_err[6], -0.01, 0.01)  # ±0.01 rad/s
    
    def get_state_estimate(self) -> np.ndarray:
        """
        获取状态估计
        
        返回:
            状态估计向量
        """
        return self.x_est.copy()
    
    def get_error_state(self) -> np.ndarray:
        """
        获取误差状态
        
        返回:
            误差状态向量
        """
        return self.x_err.copy()
    
    def get_state_covariance(self) -> np.ndarray:
        """
        获取状态协方差
        
        返回:
            状态协方差矩阵
        """
        return self.P.copy()
    
    def get_gyro_bias(self) -> float:
        """
        获取陀螺零偏估计
        
        返回:
            零偏估计值
        """
        return self.b_g
    
    def get_position_error(self) -> Tuple[float, float, float]:
        """
        获取位置误差估计
        
        返回:
            位置误差 [δx, δy, δθ]
        """
        return tuple(self.x_err[:3])
    
    def get_velocity_error(self) -> Tuple[float, float, float]:
        """
        获取速度误差估计
        
        返回:
            速度误差 [δvx, δvy, δωθ]
        """
        return tuple(self.x_err[3:6])
    
    def reset_error_state(self):
        """重置误差状态"""
        self.x_err = np.zeros(self.nerr)
        self.P *= 0.1  # 减小协方差，表示高置信度
    
    def update_noise_parameters(self, Q_new: np.ndarray, R_new: np.ndarray):
        """
        更新噪声参数
        
        参数:
            Q_new: 新的过程噪声
            R_new: 新的观测噪声
        """
        self.Q = Q_new.copy()
        self.R_gps = R_new.copy()
    
    def get_filter_status(self) -> Dict:
        """
        获取滤波器状态信息
        
        返回:
            状态信息字典
        """
        return {
            'state_estimate': self.x_est.copy(),
            'error_state': self.x_err.copy(),
            'covariance': self.P.copy(),
            'gyro_bias': self.b_g,
            'position_error': self.get_position_error(),
            'velocity_error': self.get_velocity_error()
        }

def test_eskf():
    """测试ESKF"""
    log.info("=== ESKF测试 ===")
    
    eskf = ESKF()
    
    initial_state = np.array([0.0, 0.0, 0.0, 0.1, 0.0, 0.0])
    eskf.initialize(initial_state)
    
    imu_measurement = np.array([0.0, 0.0, 0.01])
    
    log.info("初始状态:")
    log.debug(f"估计状态: {eskf.get_state_estimate()}")
    log.debug(f"误差状态: {eskf.get_error_state()}")
    
    log.info("预测步骤:")
    eskf.predict(imu_measurement, 0.1)
    log.debug(f"预测后状态: {eskf.get_state_estimate()}")
    log.debug(f"陀螺零偏: {eskf.get_gyro_bias():.6f}")
    
    log.info("GPS更新:")
    gps_measurement = np.array([0.1, 0.05, 0.01])
    eskf.update_gps(gps_measurement)
    log.debug(f"更新后状态: {eskf.get_state_estimate()}")
    log.debug(f"位置误差: {eskf.get_position_error()}")
    log.debug(f"速度误差: {eskf.get_velocity_error()}")

if __name__ == "__main__":
    test_eskf()