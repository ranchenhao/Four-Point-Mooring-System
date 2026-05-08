"""
角度传感器滤波
对8个角度传感器进行滤波处理
"""

import numpy as np
from typing import Tuple, List
from config import sensor_params
from common.logger import get_logger

log = get_logger(__name__)


class AngleFilter:
    """角度滤波器基类"""

    def __init__(self, std: float = None):
        """
        初始化角度滤波器

        参数:
            std: 角度噪声标准差 [rad]，默认从sensor_params获取
        """
        if std is None:
            std = sensor_params.angle_std
        self.std = std
        self.filtered_angle = 0.0
        self.initialized = False

    def update(self, angle: float) -> float:
        """
        更新滤波器

        参数:
            angle: 新的角度测量 [rad]

        返回:
            滤波后的角度 [rad]
        """
        raise NotImplementedError

    def reset(self):
        """重置滤波器"""
        self.initialized = False
        self.filtered_angle = 0.0


class EMAFilter(AngleFilter):
    """指数移动平均滤波器"""

    def __init__(self, std: float = None, alpha: float = None):
        """
        初始化EMA滤波器

        参数:
            std: 角度噪声标准差 [rad]
            alpha: 平滑因子 (0 < alpha < 1)，默认从sensor_params获取
        """
        super().__init__(std)
        if alpha is None:
            alpha = sensor_params.ema_alpha
        self.alpha = alpha
        self.prev_angle = 0.0
    
    def update(self, angle: float) -> float:
        """
        更新EMA滤波器
        
        参数:
            angle: 新的角度测量 [rad]
            
        返回:
            滤波后的角度 [rad]
        """
        if not self.initialized:
            self.filtered_angle = angle
            self.prev_angle = angle
            self.initialized = True
            return angle
        
        # 处理角度环绕
        angle_diff = angle - self.prev_angle
        if angle_diff > np.pi:
            angle_diff -= 2 * np.pi
        elif angle_diff < -np.pi:
            angle_diff += 2 * np.pi
        
        # 更新滤波值
        self.filtered_angle += self.alpha * angle_diff
        self.filtered_angle = self._wrap_angle(self.filtered_angle)
        
        self.prev_angle = angle
        
        return self.filtered_angle
    
    def _wrap_angle(self, angle: float) -> float:
        """将角度限制在[-π, π]范围内"""
        return np.arctan2(np.sin(angle), np.cos(angle))

class KalmanFilter(AngleFilter):
    """角度卡尔曼滤波器"""

    def __init__(self, std: float = None):
        """
        初始化角度卡尔曼滤波器

        参数:
            std: 角度噪声标准差 [rad]，默认从sensor_params获取
        """
        super().__init__(std)

        process_factor = sensor_params.kalman_process_factor
        self.Q = self.std * self.std * process_factor
        self.R = self.std * self.std
        self.P = sensor_params.kalman_initial_cov
        self.K = 0.0
    
    def update(self, angle: float) -> float:
        """
        更新卡尔曼滤波器
        
        参数:
            angle: 新的角度测量 [rad]
            
        返回:
            滤波后的角度 [rad]
        """
        if not self.initialized:
            self.filtered_angle = angle
            self.initialized = True
            return angle
        
        # 预测步骤（假设角度不变）
        x_pred = self.filtered_angle
        P_pred = self.P + self.Q
        
        # 更新步骤
        K = P_pred / (P_pred + self.R)
        self.filtered_angle = x_pred + K * (angle - x_pred)
        self.P = (1 - K) * P_pred
        
        # 处理角度环绕
        self.filtered_angle = self._wrap_angle(self.filtered_angle)
        
        return self.filtered_angle
    
    def _wrap_angle(self, angle: float) -> float:
        """将角度限制在[-π, π]范围内"""
        return np.arctan2(np.sin(angle), np.cos(angle))

class UKFFilter(AngleFilter):
    """无迹卡尔曼滤波器（角度专用）"""

    def __init__(self, std: float = None):
        """
        初始化UKF滤波器

        参数:
            std: 角度噪声标准差 [rad]，默认从sensor_params获取
        """
        super().__init__(std)

        self.alpha = sensor_params.ukf_alpha
        self.beta = sensor_params.ukf_beta
        self.kappa = sensor_params.ukf_kappa

        self.x = np.array([0.0])
        self.P = np.array([[sensor_params.kalman_initial_cov]])

        self.Q = np.array([[self.std * self.std * sensor_params.kalman_process_factor]])
        self.R = np.array([[self.std * self.std]])
    
    def update(self, angle: float) -> float:
        """
        更新UKF滤波器
        
        参数:
            angle: 新的角度测量 [rad]
            
        返回:
            滤波后的角度 [rad]
        """
        if not self.initialized:
            self.x = np.array([angle])
            self.initialized = True
            return angle
        
        # UKF预测步骤
        x_pred, P_pred = self._ukf_predict()
        
        # UKF更新步骤
        x_updated, P_updated = self._ukf_update(x_pred, P_pred, angle)
        
        self.x = x_updated
        self.P = P_updated
        
        return self.x[0]
    
    def _ukf_predict(self) -> Tuple[np.ndarray, np.ndarray]:
        """UKF预测步骤"""
        # 生成sigma点
        n = len(self.x)
        lambda_ = self.alpha**2 * (n + self.kappa) - n
        
        # 计算sigma点权重
        Wm = np.zeros(2 * n + 1)
        Wc = np.zeros(2 * n + 1)
        Wm[0] = lambda_ / (n + lambda_)
        Wc[0] = lambda_ / (n + lambda_) + (1 - self.alpha**2 + self.beta)
        Wm[1:] = 1 / (2 * (n + lambda_))
        Wc[1:] = 1 / (2 * (n + lambda_))
        
        # 生成sigma点
        sqrt_P = np.linalg.cholesky((n + lambda_) * self.P)
        sigma_points = np.zeros((2 * n + 1, n))
        sigma_points[0] = self.x
        for i in range(n):
            sigma_points[i+1] = self.x + sqrt_P[:, i]
            sigma_points[i+n+1] = self.x - sqrt_P[:, i]
        
        # 处理角度环绕
        sigma_points = np.mod(sigma_points + np.pi, 2*np.pi) - np.pi
        
        # 预测
        x_pred = np.zeros(n)
        for i in range(2 * n + 1):
            x_pred += Wm[i] * sigma_points[i]
        
        # 计算协方差
        P_pred = np.zeros((n, n))
        for i in range(2 * n + 1):
            diff = sigma_points[i] - x_pred
            diff = np.mod(diff + np.pi, 2*np.pi) - np.pi
            P_pred += Wc[i] * np.outer(diff, diff)
        
        P_pred += self.Q
        
        return x_pred, P_pred
    
    def _ukf_update(self, x_pred: np.ndarray, P_pred: np.ndarray, z: float) -> Tuple[np.ndarray, np.ndarray]:
        """UKF更新步骤"""
        n = len(x_pred)
        
        # 生成sigma点
        lambda_ = self.alpha**2 * (n + self.kappa) - n
        
        # 计算sigma点权重
        Wm = np.zeros(2 * n + 1)
        Wc = np.zeros(2 * n + 1)
        Wm[0] = lambda_ / (n + lambda_)
        Wc[0] = lambda_ / (n + lambda_) + (1 - self.alpha**2 + self.beta)
        Wm[1:] = 1 / (2 * (n + lambda_))
        Wc[1:] = 1 / (2 * (n + lambda_))
        
        # 生成sigma点
        sqrt_P = np.linalg.cholesky((n + lambda_) * P_pred)
        sigma_points = np.zeros((2 * n + 1, n))
        sigma_points[0] = x_pred
        for i in range(n):
            sigma_points[i+1] = x_pred + sqrt_P[:, i]
            sigma_points[i+n+1] = x_pred - sqrt_P[:, i]
        
        # 处理角度环绕
        sigma_points = np.mod(sigma_points + np.pi, 2*np.pi) - np.pi
        
        # 预测观测
        z_pred = np.zeros(1)
        sigma_z = np.zeros((2 * n + 1, 1))
        for i in range(2 * n + 1):
            sigma_z[i] = sigma_points[i]  # 观测就是状态
            z_pred += Wm[i] * sigma_z[i]
        
        # 计算协方差
        Pxz = np.zeros((n, 1))
        Pzz = np.zeros((1, 1))
        for i in range(2 * n + 1):
            dz = sigma_z[i] - z_pred
            dz = np.mod(dz + np.pi, 2*np.pi) - np.pi
            dx = sigma_points[i] - x_pred
            dx = np.mod(dx + np.pi, 2*np.pi) - np.pi
            Pxz += Wc[i] * np.outer(dx, dz)
            Pzz += Wc[i] * np.outer(dz, dz)
        
        Pzz += self.R
        
        # 卡尔曼增益
        K = Pxz @ np.linalg.inv(Pzz)
        
        # 更新状态和协方差
        x_updated = x_pred + K.flatten() * (z - z_pred)
        P_updated = P_pred - K @ Pzz @ K.T
        
        # 处理角度环绕
        x_updated = np.mod(x_updated + np.pi, 2*np.pi) - np.pi
        
        return x_updated, P_updated

class AngleFilterArray:
    """角度滤波器阵列"""
    
    def __init__(self, filter_type: str = 'ema'):
        """
        初始化角度滤波器阵列
        
        参数:
            filter_type: 滤波器类型 ('ema', 'kalman', 'ukf')
        """
        self.filter_type = filter_type
        self.filters = []
        
        # 创建8个滤波器
        for i in range(8):
            if filter_type == 'ema':
                self.filters.append(EMAFilter())
            elif filter_type == 'kalman':
                self.filters.append(KalmanFilter())
            elif filter_type == 'ukf':
                self.filters.append(UKFFilter())
            else:
                raise ValueError(f"不支持的滤波器类型: {filter_type}")
        
        log.success(f"角度滤波器阵列初始化完成，使用 {filter_type} 滤波器")
    
    def update_all(self, angles: np.ndarray) -> np.ndarray:
        """
        更新所有滤波器
        
        参数:
            angles: 8个角度测量值 [rad]
            
        返回:
            滤波后的角度数组 [rad]
        """
        if len(angles) != 8:
            raise ValueError(f"期望8个角度，输入{len(angles)}个")
        
        filtered_angles = np.zeros(8)
        for i, angle in enumerate(angles):
            filtered_angles[i] = self.filters[i].update(angle)
        
        return filtered_angles
    
    def reset_all(self):
        """重置所有滤波器"""
        for filter_obj in self.filters:
            filter_obj.reset()
    
    def get_filter_states(self) -> List[dict]:
        """获取所有滤波器状态"""
        states = []
        for i, filter_obj in enumerate(self.filters):
            states.append({
                'index': i,
                'type': self.filter_type,
                'filtered_value': filter_obj.filtered_angle if filter_obj.initialized else None,
                'initialized': filter_obj.initialized
            })
        return states

def test_angle_filters():
    """测试角度滤波器"""
    log.info("=== 角度滤波器测试 ===")
    
    filters = {
        'ema': EMAFilter(alpha=0.3),
        'kalman': KalmanFilter(),
        'ukf': UKFFilter()
    }
    
    true_angles = np.linspace(0, 2*np.pi, 100)
    noisy_angles = true_angles + np.random.normal(0, 0.1, 100)
    noisy_angles = np.mod(noisy_angles + np.pi, 2*np.pi) - np.pi
    
    log.info("测试滤波性能:")
    for name, filter_obj in filters.items():
        filtered_angles = []
        for angle in noisy_angles:
            filtered = filter_obj.update(angle)
            filtered_angles.append(filtered)
        
        mse = np.mean((np.array(filtered_angles) - true_angles)**2)
        log.debug(f"{name} 滤波器 MSE: {mse:.6f}")
    
    log.info("测试滤波器阵列:")
    filter_array = AngleFilterArray('ema')
    test_angles = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8])
    filtered = filter_array.update_all(test_angles)
    log.debug(f"输入角度: {test_angles}")
    log.debug(f"滤波角度: {filtered}")
    
    states = filter_array.get_filter_states()
    for state in states:
        log.debug(f"滤波器 {state['index']}: {state['filtered_value']:.4f}")

if __name__ == "__main__":
    test_angle_filters()