"""
绳索张力模型
计算四根系泊绳索的张力和力矩
"""

import numpy as np
from typing import Tuple, List, Dict, Optional
from common.utils.rotation import rotation_matrix_2d
from common.logger import get_logger

try:
    from config.vessel_params import vessel_params
except ImportError:
    vessel_params = None

log = get_logger(__name__)


class RopeModel:
    """绳索张力模型类"""

    def __init__(self, vessel_params_obj=None, dt: float = 0.1):
        """
        初始化绳索模型

        参数:
            vessel_params_obj: 船体参数对象，如果为None则使用全局vessel_params
            dt: 仿真时间步长
        """
        vp = vessel_params_obj if vessel_params_obj is not None else vessel_params

        if vp is None:
            raise ValueError("vessel_params is required. Please import from config.vessel_params")

        self.anchor_positions = vp.anchor_positions_3d.copy()
        self.rope_stiffness = vp.rope_stiffness
        self.rope_damping = vp.rope_damping
        self.max_tension = vp.tension_max
        self.min_tension = vp.tension_min
        self.corners = vp.corners.copy()
        self.winch_drum_radius = vp.winch_drum_radius

        self.dt = dt

        self.initial_lengths = self._calculate_initial_lengths()

        log.success("绳索张力模型初始化完成")
        log.debug(f"最大张力: {self.max_tension}N")
        log.debug(f"锚点位置:\n{self.anchor_positions}")
    
    def _calculate_initial_lengths(self):
        """计算初始绳长"""
        lengths = []
        initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        
        connection_points = self._get_connection_points(initial_state)
        
        for i, corner in enumerate(self.corners):
            vessel_pos = np.array([connection_points[i, 0], connection_points[i, 1], 0.0])
            rope_vec = self.anchor_positions[i] - vessel_pos
            length = np.linalg.norm(rope_vec)
            lengths.append(length)
            
        return np.array(lengths)
    
    def calculate_rope_lengths(self, state: np.ndarray) -> np.ndarray:
        """
        计算绳索长度
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            
        返回:
            绳索长度数组
        """
        x, y, theta, vx, vy, omega = state
        
        # 获取连接点位置
        connection_points = self._get_connection_points(state)
        
        # 计算绳长
        lengths = np.zeros(4)
        for i in range(4):
            # 绳索向量（从锚点到船体）
            rope_vector = self.anchor_positions[i] - np.array([connection_points[i, 0], connection_points[i, 1], 0])
            lengths[i] = np.linalg.norm(rope_vector)
        
        return lengths
    
    def calculate_rope_unit_vectors(self, state: np.ndarray) -> np.ndarray:
        """
        计算绳索单位向量
        
        参数:
            state: 状态向量
            
        返回:
            绳索单位向量数组 (4, 3)
        """
        x, y, theta, vx, vy, omega = state
        
        connection_points = self._get_connection_points(state)
        
        unit_vectors = np.zeros((4, 3))
        for i in range(4):
            rope_vector = self.anchor_positions[i] - np.array([connection_points[i, 0], connection_points[i, 1], 0])
            lengths = np.linalg.norm(rope_vector)
            
            if lengths > 1e-6:
                unit_vectors[i] = rope_vector / lengths
            else:
                unit_vectors[i] = np.array([0, 0, -1])
        
        return unit_vectors
    
    def _calculate_unit_vectors_from_filtered_angles(self, filtered_angles: np.ndarray) -> np.ndarray:
        """从滤波后的角度数组计算绳索单位向量"""
        horizontal_angles = filtered_angles[::2]  # [h0,h1,h2,h3]
        vertical_angles = filtered_angles[1::2]    # [v0,v1,v2,v3]
        
        unit_vectors = np.zeros((4, 3))
        for i in range(4):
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
    
    def get_rope_directions_2d(self, state: np.ndarray = None) -> np.ndarray:
        """
        获取绳索2D方向向量
        
        参数:
            state: 状态向量
            
        返回:
            绳索2D方向向量数组 (4, 2)
        """
        if state is not None:
            connection_points = self._get_connection_points(state)
            
            directions = np.zeros((4, 2))
            for i in range(4):
                dx = self.anchor_positions[i, 0] - connection_points[i, 0]
                dy = self.anchor_positions[i, 1] - connection_points[i, 1]
                norm = np.sqrt(dx**2 + dy**2)
                if norm > 1e-6:
                    directions[i, 0] = dx / norm
                    directions[i, 1] = dy / norm
                else:
                    directions[i, 0] = 0
                    directions[i, 1] = -1
            
            return directions
        else:
            directions = np.zeros((4, 2))
            for i in range(4):
                anchor = self.anchor_positions[i]
                corner = self.corners[i]
                dx = anchor[0] - corner[0]
                dy = anchor[1] - corner[1]
                norm = np.sqrt(dx**2 + dy**2)
                if norm > 1e-6:
                    directions[i, 0] = dx / norm
                    directions[i, 1] = dy / norm
                else:
                    directions[i, 0] = 0
                    directions[i, 1] = -1
            return directions
    
    def calculate_tensions(self, state: np.ndarray, control_tensions: np.ndarray) -> np.ndarray:
        """
        计算绳索张力
        
        参数:
            state: 状态向量
            control_tensions: 控制张力（来自张力分配）
            
        返回:
            实际绳索张力数组
        """
        # 获取绳索长度和单位向量
        lengths = self.calculate_rope_lengths(state)
        unit_vectors = self.calculate_rope_unit_vectors(state)
        
        # 计算速度（用于阻尼力）
        _, _, _, vx, vy, omega = state
        
        # 计算绳长变化率（简化计算）
        length_velocities = np.zeros(4)
        # 这里需要更精确的速度计算，简化版本
        
        # 计算张力
        tensions = np.zeros(4)
        for i in range(4):
            # 弹性力
            elastic_force = self.rope_stiffness * (lengths[i] - self.initial_lengths[i])
            
            # 阻尼力
            damping_force = self.rope_damping * length_velocities[i]
            
            # 总张力
            total_tension = elastic_force + damping_force + control_tensions[i]
            
            # 应用约束
            tensions[i] = np.clip(total_tension, self.min_tension, self.max_tension)
        
        return tensions
    
    def calculate_forces(self, state: np.ndarray, tensions: np.ndarray) -> Tuple[np.ndarray, float]:
        """
        计算绳索产生的力和力矩
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            tensions: 绳索张力数组
            
        返回:
            force, moment: 力向量 [Fx, Fy] 和力矩 Mz
        """
        x, y, theta, vx, vy, omega = state
        
        connection_points = self._get_connection_points(state)
        unit_vectors = self.calculate_rope_unit_vectors(state)
        
        # 计算总力
        total_force = np.zeros(2)
        total_moment = 0.0
        
        for i in range(4):
            # 张力向量（只考虑x,y分量）
            tension_vector_2d = tensions[i] * unit_vectors[i, :2]
            total_force += tension_vector_2d
            
            # 计算力矩（相对于船体中心）
            # 连接点相对于中心的位置
            r_x = connection_points[i, 0] - x
            r_y = connection_points[i, 1] - y
            
            # 力矩 = r × F
            moment = r_x * tension_vector_2d[1] - r_y * tension_vector_2d[0]
            total_moment += moment
        
        return total_force, total_moment

    def compute_tensions_from_torques(
        self,
        torques: np.ndarray,
        state: np.ndarray,
        last_tensions: Optional[np.ndarray] = None
    ) -> np.ndarray:
        """
        根据电机扭矩计算实际绳索张力

        模型：
        - 扭矩控制绞车收绳：扭矩 > 0 表示收绳，增加张力
        - 扭矩 = 0 时：可能放绳（受重力、船体运动影响）
        - 考虑绳索弹性和阻尼

        参数:
            torques: 电机扭矩数组 (4,) - 单位 Nm
            state: 船体状态 [x, y, theta, vx, vy, omega]
            last_tensions: 上一时刻绳索张力数组 (4,)

        返回:
            实际绳索张力数组 (4,)
        """
        current_lengths = self.calculate_rope_lengths(state)

        rope_length_changes = np.zeros(4)
        for i in range(4):
            if torques[i] > 0:
                rope_length_changes[i] = -self.winch_drum_radius * torques[i] / self.rope_stiffness

        if last_tensions is not None:
            tensions = last_tensions.copy()
            for i in range(4):
                elastic_change = self.rope_stiffness * (current_lengths[i] - self.initial_lengths[i])
                damping_change = self.rope_damping * rope_length_changes[i] / self.dt if self.dt > 0 else 0
                tensions[i] = last_tensions[i] + elastic_change - damping_change
        else:
            tensions = np.zeros(4)
            for i in range(4):
                elastic_force = self.rope_stiffness * (current_lengths[i] - self.initial_lengths[i])
                tensions[i] = elastic_force

        tensions = np.clip(tensions, self.min_tension, self.max_tension)

        return tensions
    
    def _get_connection_points(self, state: np.ndarray) -> np.ndarray:
        """
        获取绳索连接点位置（内部函数）

        参数:
            state: 状态向量

        返回:
            连接点位置数组 (4, 3)
        """
        x, y, theta, vx, vy, omega = state

        R = rotation_matrix_2d(theta)

        connection_points = np.zeros((4, 3))
        for i, corner in enumerate(self.corners):
            local_pos = corner

            world_pos = R @ local_pos

            connection_points[i] = [x + world_pos[0], y + world_pos[1], 0.0]

        return connection_points
    
    def check_tension_constraints(self, tensions: np.ndarray) -> bool:
        """
        检查张力约束
        
        参数:
            tensions: 张力数组
            
        返回:
            是否满足约束
        """
        return np.all((tensions >= self.min_tension) & (tensions <= self.max_tension))
    
    def get_tension_statistics(self, tensions: np.ndarray) -> dict:
        """
        获取张力统计信息
        
        参数:
            tensions: 张力数组
            
        返回:
            统计信息字典
        """
        return {
            'min': np.min(tensions),
            'max': np.max(tensions),
            'mean': np.mean(tensions),
            'std': np.std(tensions),
            'sum': np.sum(tensions)
        }
    
    def calculate_rope_angles(self, state: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        计算绳索角度（用于角度传感器模拟）
        
        参数:
            state: 状态向量
            
        返回:
            horizontal_angles, vertical_angles: 水平和垂直角度数组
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
            dz = self.anchor_positions[i, 2] - connection_points[i, 2]
            
            # 水平方位角
            horizontal_angles[i] = np.arctan2(dy, dx)
            
            # 垂直俯仰角
            horizontal_distance = np.sqrt(dx**2 + dy**2)
            vertical_angles[i] = np.arctan2(dz, horizontal_distance)
        
        return horizontal_angles, vertical_angles

def test_rope_model():
    """测试绳索张力模型"""
    log.info("=== 绳索张力模型测试 ===")
    
    rope_model = RopeModel()
    
    test_state = np.array([10.0, 5.0, 0.1, 0.0, 0.0, 0.0])
    test_tensions = np.array([5000.0, 5000.0, 5000.0, 5000.0])
    
    log.info("测试绳索长度计算:")
    lengths = rope_model.calculate_rope_lengths(test_state)
    log.debug(f"绳索长度: {lengths}")
    
    log.info("测试绳索单位向量:")
    unit_vectors = rope_model.calculate_rope_unit_vectors(test_state)
    log.debug(f"绳索单位向量:\n{unit_vectors}")
    
    log.info("测试力和力矩计算:")
    force, moment = rope_model.calculate_forces(test_state, test_tensions)
    log.debug(f"绳索总力: {force}")
    log.debug(f"绳索总力矩: {moment}")
    
    log.info("测试张力约束:")
    is_valid = rope_model.check_tension_constraints(test_tensions)
    log.debug(f"张力约束满足: {is_valid}")
    
    log.info("测试张力统计:")
    stats = rope_model.get_tension_statistics(test_tensions)
    log.debug(f"张力统计: {stats}")
    
    log.info("测试绳索角度计算:")
    h_angles, v_angles = rope_model.calculate_rope_angles(test_state)
    log.debug(f"水平角度 (deg): {np.rad2deg(h_angles)}")
    log.debug(f"垂直角度 (deg): {np.rad2deg(v_angles)}")

if __name__ == "__main__":
    test_rope_model()