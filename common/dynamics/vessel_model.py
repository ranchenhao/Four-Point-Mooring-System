"""
船体动力学模型
实现三自由度（x, y, θ）船体动力学模型，包括：
- 刚体动力学
- 水动力（附加质量、线性阻尼、二次阻尼）
- 绳索张力
- 环境扰动
"""

import numpy as np
from typing import Tuple, List
from config.vessel_params import vessel_params
from .rope_model import RopeModel
from common.logger import get_logger
from common.utils.rotation import rotation_matrix_2d

try:
    from simulation.environment.disturbance import EnvironmentDisturbance
    HAS_DISTURBANCE = True
except ImportError:
    HAS_DISTURBANCE = False

log = get_logger(__name__)


class VesselDynamics:
    """船体动力学模型类"""

    def __init__(self, vessel_params_obj=None, rope_model=None):
        """初始化船体动力学模型

        参数:
            vessel_params_obj: 船体参数对象
            rope_model: 外部传入的绳索模型（可选），如果不传则内部创建
        """
        vp = vessel_params_obj if vessel_params_obj is not None else vessel_params

        self.M11 = vp.M11
        self.M22 = vp.M22
        self.M33 = vp.M33
        self.M12 = vp.M12
        self.M21 = vp.M21

        self.cx = vp.linear_damping_x
        self.cy = vp.linear_damping_y
        self.cx2 = vp.quadratic_damping_x
        self.cy2 = vp.quadratic_damping_y
        self.c_theta = vp.linear_damping_theta
        self.cx1 = vp.directional_damping_x
        self.cy1 = vp.directional_damping_y

        self.corners = vp.corners.copy()
        self.mass = vp.mass

        self.M = np.array([
            [self.M11, self.M12, 0],
            [self.M21, self.M22, 0],
            [0, 0, self.M33]
        ])

        try:
            self.M_inv = np.linalg.inv(self.M)
        except np.linalg.LinAlgError:
            log.warning("质量矩阵奇异，使用伪逆")
            self.M_inv = np.linalg.pinv(self.M)

        if rope_model is not None:
            self.rope_model = rope_model
        else:
            self.rope_model = RopeModel(vp)

        if HAS_DISTURBANCE:
            self.env_disturbance = EnvironmentDisturbance()
        else:
            self.env_disturbance = None

        log.success("船体动力学模型初始化完成")
        log.debug(f"质量矩阵:\n{self.M}")
    
    def state_derivative(self, state: np.ndarray, rope_tensions: np.ndarray, 
                        disturbances: np.ndarray, control_input: np.ndarray) -> np.ndarray:
        """
        计算状态导数
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            rope_tensions: 绳索张力向量 [T1, T2, T3, T4]
            disturbances: 环境扰动力 [Fx_dist, Fy_dist, Mz_dist]
            control_input: 控制输入 [Fx_ctrl, Fy_ctrl, Mz_ctrl]
            
        返回:
            状态导数 [ẋ, ẏ, θ̇, ẋ̇, ẏ̇, ω̇θ]
        """
        x, y, theta, vx, vy, omega = state
        
        # 1. 位置导数
        pos_dot = np.array([vx, vy, omega])
        
        # 2. 速度计算（动力学方程）
        # 速度向量
        velocity = np.array([vx, vy])
        
        # 速度大小和方向
        speed = np.linalg.norm(velocity)
        if speed > 1e-6:
            v_direction = velocity / speed
        else:
            v_direction = np.array([1.0, 0.0])
        
        # 线性阻尼力
        damping_linear = -np.array([self.cx * vx, self.cy * vy])
        
        # 二次阻尼力
        damping_quadratic = -np.array([self.cx2 * vx * abs(vx), self.cy2 * vy * abs(vy)])
        
        # 方向相关阻尼力
        damping_directional = -np.array([
            self.cx1 * vx * (vx * v_direction[0] + vy * v_direction[1]),
            self.cy1 * vy * (vx * v_direction[0] + vy * v_direction[1])
        ])
        
        # 总阻尼力
        total_damping = damping_linear + damping_quadratic + damping_directional
        
        # 3. 绳索张力和力矩
        rope_force, rope_moment = self.rope_model.calculate_forces(state, rope_tensions)
        
        # 4. 姿态阻尼力矩
        damping_moment = -self.c_theta * omega
        
        # 5. 总力和力矩
        total_force = (total_damping + rope_force + 
                      disturbances[:2] + control_input[:2])
        total_moment = (rope_moment + damping_moment + 
                       disturbances[2] + control_input[2])
        
        # 6. 加速度计算
        acceleration = self.M_inv @ np.array([
            total_force[0] - self.M12 * omega * omega,
            total_force[1] - self.M21 * omega * omega,
            total_moment
        ])
        
        # 7. 完整状态导数
        state_dot = np.concatenate([pos_dot, acceleration])
        
        return state_dot
    
    def runge_kutta_4(self, state: np.ndarray, rope_tensions: np.ndarray,
                       disturbances: np.ndarray, control_input: np.ndarray,
                       dt: float) -> np.ndarray:
        """
        4阶Runge-Kutta积分
        
        参数:
            state: 当前状态
            rope_tensions: 绳索张力
            disturbances: 环境扰动
            control_input: 控制输入
            dt: 时间步长
            
        返回:
            更新后的状态
        """
        k1 = dt * self.state_derivative(state, rope_tensions, disturbances, control_input)
        k2 = dt * self.state_derivative(state + k1/2, rope_tensions, disturbances, control_input)
        k3 = dt * self.state_derivative(state + k2/2, rope_tensions, disturbances, control_input)
        k4 = dt * self.state_derivative(state + k3, rope_tensions, disturbances, control_input)
        
        return state + (k1 + 2*k2 + 2*k3 + k4) / 6
    
    def euler_integration(self, state: np.ndarray, rope_tensions: np.ndarray,
                          disturbances: np.ndarray, control_input: np.ndarray,
                          dt: float) -> np.ndarray:
        """
        欧拉积分（用于测试或低精度需求）
        
        参数:
            state: 当前状态
            rope_tensions: 绳索张力
            disturbances: 环境扰动
            control_input: 控制输入
            dt: 时间步长
            
        返回:
            更新后的状态
        """
        state_dot = self.state_derivative(state, rope_tensions, disturbances, control_input)
        return state + dt * state_dot
    
    def integrate_step(self, state: np.ndarray, rope_tensions: np.ndarray,
                      disturbances: np.ndarray, control_input: np.ndarray,
                      dt: float, integrator: str = 'rk4') -> np.ndarray:
        """
        单步积分
        
        参数:
            state: 当前状态
            rope_tensions: 绳索张力
            disturbances: 环境扰动
            control_input: 控制输入
            dt: 时间步长
            integrator: 积分器类型 ('rk4' 或 'euler')
            
        返回:
            更新后的状态
        """
        if integrator == 'rk4':
            return self.runge_kutta_4(state, rope_tensions, disturbances, control_input, dt)
        elif integrator == 'euler':
            return self.euler_integration(state, rope_tensions, disturbances, control_input, dt)
        else:
            raise ValueError(f"不支持的积分器类型: {integrator}")
    
    def get_rope_connection_points(self, state: np.ndarray) -> np.ndarray:
        """
        获取船体绳索连接点在世界坐标系中的位置
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            
        返回:
            连接点位置数组 (4, 2)
        """
        x, y, theta, vx, vy, omega = state
        
        # 旋转矩阵
        R = rotation_matrix_2d(theta)
        
        # 计算连接点位置（船体坐标系转世界坐标系）
        connection_points = np.zeros((4, 2))
        for i, corner in enumerate(self.corners):
            # 船体坐标系中的位置
            local_pos = corner
            
            # 旋转到世界坐标系
            world_pos = R @ local_pos
            
            # 平移到世界坐标系中的绝对位置
            connection_points[i] = [x + world_pos[0], y + world_pos[1]]
        
        return connection_points
    
    def calculate_rope_forces(self, state: np.ndarray, rope_tensions: np.ndarray) -> Tuple[np.ndarray, float]:
        """
        计算绳索产生的力和力矩（独立函数，用于测试）
        
        参数:
            state: 状态向量
            rope_tensions: 绳索张力
            
        返回:
            force, moment: 力和力矩
        """
        return self.rope_model.calculate_forces(state, rope_tensions)
    
    def validate_state(self, state: np.ndarray) -> bool:
        """
        验证状态向量是否合理
        
        参数:
            state: 状态向量
            
        返回:
            是否有效
        """
        # 检查NaN或无穷大
        if not np.all(np.isfinite(state)):
            return False
        
        # 检查速度是否过大
        speed = np.sqrt(state[3]**2 + state[4]**2)
        if speed > 10.0:  # 最大速度限制
            return False
        
        # 检查角速度是否过大
        if abs(state[5]) > 1.0:  # 最大角速度限制 [rad/s]
            return False
        
        return True
    
    def get_energy(self, state: np.ndarray) -> dict:
        """
        计算系统能量
        
        参数:
            state: 状态向量
            
        返回:
            能量字典
        """
        x, y, theta, vx, vy, omega = state
        
        # 动能
        kinetic_energy = 0.5 * (self.M11 * vx**2 + self.M22 * vy**2 + self.M33 * omega**2)
        
        # 势能（假设水面为势能零点，船体在水面上）
        potential_energy = self.mass * 9.81 * 0.0
        
        return {
            'kinetic': kinetic_energy,
            'potential': potential_energy,
            'total': kinetic_energy + potential_energy
        }

def test_vessel_dynamics():
    """测试船体动力学模型"""
    log.info("=== 船体动力学模型测试 ===")
    
    dynamics = VesselDynamics()
    
    test_state = np.array([0.0, 0.0, 0.0, 0.1, 0.0, 0.0])
    test_tensions = np.array([1000.0, 1000.0, 1000.0, 1000.0])
    test_disturbances = np.array([100.0, 50.0, 1000.0])
    test_control = np.array([500.0, 300.0, 2000.0])
    
    log.info("测试状态导数计算:")
    state_dot = dynamics.state_derivative(test_state, test_tensions, test_disturbances, test_control)
    log.debug(f"状态导数: {state_dot}")
    
    log.info("测试Runge-Kutta积分:")
    new_state = dynamics.integrate_step(test_state, test_tensions, test_disturbances, test_control, 0.1, 'rk4')
    log.debug(f"新状态: {new_state}")
    
    log.info("测试绳索连接点:")
    connection_points = dynamics.get_rope_connection_points(test_state)
    log.debug(f"连接点位置:\n{connection_points}")
    
    log.info("测试能量计算:")
    energy = dynamics.get_energy(test_state)
    log.debug(f"能量: {energy}")

if __name__ == "__main__":
    test_vessel_dynamics()