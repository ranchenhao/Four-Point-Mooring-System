"""
浮体平台三自由度定位控制系统仿真参数配置文件
集中管理所有可调参数，包括船体、传感器、控制器等参数
"""

import numpy as np
from typing import List, Tuple

# ============================================================================
# 船体物理参数
# ============================================================================

class VesselParams:
    """船体物理参数"""
    def __init__(self):
        # 船体几何参数
        self.length = 25.0        # 船体长度 [m]
        self.width = 10.0         # 船体宽度 [m] 
        self.mass = 10000.0       # 船体质量 [kg]
        
        # 船体角位置（相对于中心）
        self.corners = np.array([
            [-self.length/2, -self.width/2],  # 左前
            [self.length/2, -self.width/2],   # 右前
            [-self.length/2, self.width/2],   # 左后
            [self.length/2, self.width/2]     # 右后
        ])
        
        # 转动惯量（简化模型，假设为矩形）
        self.Ixx = self.mass * (self.width**2) / 12    # 横摇惯量（不考虑）
        self.Iyy = self.mass * (self.length**2) / 12   # 纵摇惯量（不考虑）
        self.Izz = self.mass * (self.length**2 + self.width**2) / 12  # 首摇惯量
        
        # 水动力附加质量系数
        self.added_mass_x = 0.1 * self.mass    # x方向附加质量
        self.added_mass_y = 0.15 * self.mass   # y方向附加质量
        self.added_mass_z = 0.05 * self.mass   # z方向附加质量（垂荡）
        self.added_mass_theta = 0.2 * self.Izz # 首摇附加转动惯量
        
        # 质量矩阵（包含附加质量）
        self.M11 = self.mass + self.added_mass_x
        self.M22 = self.mass + self.added_mass_y  
        self.M33 = self.Izz + self.added_mass_theta
        self.M12 = 0.0  # 耦合项，简化假设为0
        self.M21 = 0.0
        
        # 线性阻尼系数
        self.linear_damping_x = 2000.0
        self.linear_damping_y = 2500.0
        self.linear_damping_theta = 50000.0
        
        # 二次阻尼系数
        self.quadratic_damping_x = 5000.0
        self.quadratic_damping_y = 6000.0
        self.quadratic_damping_theta = 100000.0
        
        # 方向相关阻尼系数
        self.directional_damping_x = 1000.0
        self.directional_damping_y = 1200.0

# ============================================================================
# 绳索参数
# ============================================================================

class RopeParams:
    """绳索参数"""
    def __init__(self):
        # 锚点位置（相对于原点，水深10m）
        self.anchor_depth = 10.0  # 水深 [m]
        self.anchor_offset = 75.0  # 水平偏移 [m]
        
        # 锚点位置
        self.anchor_positions = np.array([
            [-self.anchor_offset, -self.anchor_offset, -self.anchor_depth],  # 左前
            [self.anchor_offset, -self.anchor_offset, -self.anchor_depth],   # 右前
            [-self.anchor_offset, self.anchor_offset, -self.anchor_depth],   # 左后
            [self.anchor_offset, self.anchor_offset, -self.anchor_depth]     # 右后
        ])
        
        # 绳索参数
        self.rope_stiffness = 1e6      # 绳索刚度 [N/m]
        self.rope_damping = 1e4        # 绳索阻尼 [N/(m/s)]
        self.max_tension = 50000.0     # 最大张力 [N]
        self.min_tension = 0.0         # 最小张力 [N]
        
        # 绳索初始长度（根据几何关系计算）
        self.initial_lengths = self._calculate_initial_lengths()
        
    def _calculate_initial_lengths(self):
        """计算初始绳长"""
        lengths = []
        for corner in VesselParams().corners:
            # 船体连接点位置（水面）
            vessel_pos = np.array([corner[0], corner[1], 0.0])
            
            # 计算绳长
            rope_vec = self.anchor_positions - vessel_pos
            length = np.linalg.norm(rope_vec)
            lengths.append(length)
            
        return np.array(lengths)

# ============================================================================
# 传感器参数
# ============================================================================

class SensorParams:
    """传感器参数"""
    def __init__(self):
        # GPS参数
        self.gps_std = 0.5           # 位置噪声标准差 [m]
        self.gps_antenna_separation = 5.0  # 双天线间距 [m]
        self.gps_positions = np.array([
            [-self.gps_antenna_separation/2, 0],   # 天线1位置（船体系）
            [self.gps_antenna_separation/2, 0]     # 天线2位置（船体系）
        ])
        
        # IMU参数
        self.imu_omega_std = 0.01    # 角速度噪声标准差 [rad/s]
        self.imu_accel_std = 0.1     # 加速度噪声标准差 [m/s²]
        self.imu_bias_std = 0.001    # 陀螺零偏噪声标准差 [rad/s]
        
        # 角度传感器参数（每角2个，共8个）
        self.angle_std = np.deg2rad(0.5)  # 角度噪声标准差 [rad]
        self.angle_positions = [
            (-1, -1, 'horizontal'),  # 左前水平
            (-1, -1, 'vertical'),   # 左前垂直
            (1, -1, 'horizontal'),   # 右前水平
            (1, -1, 'vertical'),    # 右前垂直
            (-1, 1, 'horizontal'),   # 左后水平
            (-1, 1, 'vertical'),    # 左后垂直
            (1, 1, 'horizontal'),   # 右后水平
            (1, 1, 'vertical')      # 右后垂直
        ]
        
        # 编码器参数
        self.encoder_std = 0.02      # 绳长测量噪声标准差 [m]

# ============================================================================
# 控制器参数
# ============================================================================

class ControllerParams:
    """控制器参数"""
    def __init__(self):
        # PID控制器参数
        self.pid_x = {
            'kp': 5000.0,   # 位置比例增益
            'ki': 100.0,    # 位置积分增益
            'kd': 8000.0,   # 速度微分增益
            'output_limit': 30000.0,  # 输出限幅
            'integral_limit': 50000.0  # 积分限幅
        }
        
        self.pid_y = {
            'kp': 5000.0,
            'ki': 100.0,
            'kd': 8000.0,
            'output_limit': 30000.0,
            'integral_limit': 50000.0
        }
        
        self.pid_theta = {
            'kp': 30000.0,  # 姿态控制需要更大的比例增益
            'ki': 500.0,
            'kd': 50000.0,
            'output_limit': 100000.0,
            'integral_limit': 200000.0
        }
        
        # 电机参数
        self.motor_time_constant = 0.1  # 电机时间常数 [s]
        self.motor_max_torque = 1000.0  # 最大电机转矩 [N·m]
        self.motor_max_speed = 2.0      # 最大收放速度 [m/s]
        
        # 张力分配参数
        self.allocation_method = 'weighted_pseudo_inverse'  # 'weighted_pseudo_inverse' or 'qp'
        self.allocation_weights = np.array([1.0, 1.0, 1.0, 1.0])  # 绳索权重
        self.force_allocation_threshold = 1e-6  # 力分配阈值

# ============================================================================
# 仿真参数
# ============================================================================

class SimulationParams:
    """仿真参数"""
    def __init__(self):
        # 时间参数
        self.dt = 0.1              # 仿真步长 [s]
        self.total_time = 200.0    # 总仿真时间 [s]
        self.time_steps = int(self.total_time / self.dt)
        
        # 积分器参数
        self.integrator = 'rk4'    # 'rk4' or 'euler'
        self.rk4_steps = 4         # RK4子步数
        
        # 初始条件：设置在轨迹起点(转弯半径, 0)，给定初始速度跟踪轨迹
        self.initial_state = np.array([2.5, 0.0, 0.0, 0.5, 0.0, 0.0])  # [x, y, θ, vx, vy, ωθ]
        
        # 轨迹参数
        self.trajectory_size = 20.0       # 正方形边长 [m]
        self.trajectory_speed = 0.5       # 轨迹速度 [m/s]
        self.turning_radius = 2.5        # 转弯半径 [m]
        self.turning_time_ratio = 0.2     # 转弯时间比例
        
        # 环境扰动参数
        self.wind_force_std = 100.0      # 风力标准差 [N]
        self.wave_force_std = 50.0       # 波浪力标准差 [N]
        self.current_force_std = 30.0     # 水流力标准差 [N]
        
        # 绳索单位向量计算方式
        self.use_angle_sensor_for_rope = True  # 是否使用角度传感器计算绳索单位向量

# ============================================================================
# UKF参数
# ============================================================================

class UKFParams:
    """UKF滤波器参数"""
    def __init__(self):
        # UKF参数
        self.alpha = 1e-3         # sigma点分布参数
        self.beta = 2.0          # sigma点分布参数
        self.kappa = 0.0         # sigma点分布参数
        
        # 引用传感器参数
        gps_std = sensor_params.gps_std
        imu_accel_std = sensor_params.imu_accel_std
        imu_omega_std = sensor_params.imu_omega_std
        
        # 初始状态协方差
        self.P0 = np.diag([
            1.0,    # 位置误差
            1.0,    # 位置误差
            np.deg2rad(1.0),  # 姿态误差
            0.5,    # 速度误差
            0.5,    # 速度误差
            np.deg2rad(0.5),  # 角速度误差
            np.deg2rad(0.01)  # 陀螺零偏误差
        ])
        
        # 过程噪声协方差
        self.Q = np.diag([
            0.01,   # 位置过程噪声
            0.01,   # 位置过程噪声
            np.deg2rad(0.01),  # 姿态过程噪声
            0.1,    # 速度过程噪声
            0.1,    # 速度过程噪声
            np.deg2rad(0.01),  # 角速度过程噪声
            np.deg2rad(0.001)  # 陀螺零偏过程噪声
        ])
        
        # 观测噪声协方差
        self.R_gps = np.diag([
            gps_std**2,
            gps_std**2,
            np.deg2rad(0.1)**2   # 航向角噪声
        ])
        
        self.R_imu = np.diag([
            imu_accel_std**2,
            imu_accel_std**2,
            imu_omega_std**2
        ])

# ============================================================================
# 全局参数实例
# ============================================================================

vessel_params = VesselParams()
rope_params = RopeParams()
sensor_params = SensorParams()
controller_params = ControllerParams()
simulation_params = SimulationParams()
ukf_params = UKFParams()

# ============================================================================
# 工具函数
# ============================================================================

def rotation_matrix_2d(theta: float) -> np.ndarray:
    """2D旋转矩阵"""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])

def degree_to_radian(degrees: float) -> float:
    """角度转弧度"""
    return np.deg2rad(degrees)

def radian_to_degree(radians: float) -> float:
    """弧度转角度"""
    return np.rad2deg(radians)

def get_time_array() -> np.ndarray:
    """获取时间数组"""
    return np.arange(0, simulation_params.total_time, simulation_params.dt)

def print_system_info():
    """打印系统信息"""
    print("=== 浮体平台三自由度定位控制系统 ===")
    print(f"船体尺寸: {vessel_params.length}m × {vessel_params.width}m")
    print(f"船体质量: {vessel_params.mass}kg")
    print(f"锚点水深: {rope_params.anchor_depth}m")
    print(f"仿真步长: {simulation_params.dt}s")
    print(f"总仿真时间: {simulation_params.total_time}s")
    print(f"轨迹速度: {simulation_params.trajectory_speed}m/s")
    print("=" * 50)

if __name__ == "__main__":
    print_system_info()