"""
绳索张力模型
计算四根系泊绳索的张力和力矩
"""

import numpy as np
from typing import Tuple, List
from config.params import rope_params, vessel_params
from utils.rotation import rotation_matrix_2d

class RopeModel:
    """绳索张力模型类"""
    
    def __init__(self):
        """初始化绳索模型"""
        # 绳索参数
        self.anchor_positions = rope_params.anchor_positions
        self.rope_stiffness = rope_params.rope_stiffness
        self.rope_damping = rope_params.rope_damping
        self.max_tension = rope_params.max_tension
        self.min_tension = rope_params.min_tension
        self.initial_lengths = rope_params.initial_lengths
        
        # 船体角位置
        self.corners = vessel_params.corners
        
        print("绳索张力模型初始化完成")
        print(f"最大张力: {self.max_tension}N")
        print(f"锚点位置:\n{self.anchor_positions}")
    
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
    
    def calculate_rope_unit_vectors(self, state: np.ndarray, 
                                     use_angle_sensor: bool = False,
                                     filtered_angles: np.ndarray = None) -> np.ndarray:
        """
        计算绳索单位向量
        
        参数:
            state: 状态向量
            use_angle_sensor: 是否使用角度传感器计算单位向量
            filtered_angles: 滤波后的角度数组 (8元素, [h1,v1,h2,v2,h3,v3,h4,v4])
            
        返回:
            绳索单位向量数组 (4, 3)
        """
        if use_angle_sensor and filtered_angles is not None:
            return self._calculate_unit_vectors_from_filtered_angles(filtered_angles)
        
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
    
    def get_rope_directions_2d(self, state: np.ndarray = None,
                                use_angle_sensor: bool = False,
                                filtered_angles: np.ndarray = None) -> np.ndarray:
        """
        获取绳索2D方向向量
        
        参数:
            state: 状态向量 (用于锚点计算模式，当use_angle_sensor=False时需要)
            use_angle_sensor: 是否使用角度传感器
            filtered_angles: 滤波后的角度数组 (8元素)
            
        返回:
            绳索2D方向向量数组 (4, 2)
        """
        if use_angle_sensor and filtered_angles is not None:
            horizontal_angles = filtered_angles[::2]
            vertical_angles = filtered_angles[1::2]
            
            directions = np.zeros((4, 2))
            for i in range(4):
                cos_h = np.cos(horizontal_angles[i])
                sin_h = np.sin(horizontal_angles[i])
                cos_v = np.cos(vertical_angles[i])
                
                directions[i, 0] = cos_h * cos_v
                directions[i, 1] = sin_h * cos_v
            
            return directions
        elif state is not None:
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
    
    def calculate_forces(self, state: np.ndarray, tensions: np.ndarray,
                         use_angle_sensor: bool = False,
                         filtered_angles: np.ndarray = None) -> Tuple[np.ndarray, float]:
        """
        计算绳索产生的力和力矩
        
        参数:
            state: 状态向量 [x, y, θ, vx, vy, ωθ]
            tensions: 绳索张力数组
            use_angle_sensor: 是否使用角度传感器计算单位向量
            filtered_angles: 滤波后的角度数组 (8元素, [h1,v1,h2,v2,h3,v3,h4,v4])
            
        返回:
            force, moment: 力向量 [Fx, Fy] 和力矩 Mz
        """
        x, y, theta, vx, vy, omega = state
        
        connection_points = self._get_connection_points(state)
        unit_vectors = self.calculate_rope_unit_vectors(
            state, use_angle_sensor, filtered_angles)
        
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
    print("=== 绳索张力模型测试 ===")
    
    # 创建绳索模型
    rope_model = RopeModel()
    
    # 测试状态（偏离原点）
    test_state = np.array([10.0, 5.0, 0.1, 0.0, 0.0, 0.0])
    
    # 测试张力
    test_tensions = np.array([5000.0, 5000.0, 5000.0, 5000.0])
    
    print("测试绳索长度计算:")
    lengths = rope_model.calculate_rope_lengths(test_state)
    print(f"绳索长度: {lengths}")
    
    print("\n测试绳索单位向量:")
    unit_vectors = rope_model.calculate_rope_unit_vectors(test_state)
    print(f"绳索单位向量:\n{unit_vectors}")
    
    print("\n测试力和力矩计算:")
    force, moment = rope_model.calculate_forces(test_state, test_tensions)
    print(f"绳索总力: {force}")
    print(f"绳索总力矩: {moment}")
    
    print("\n测试张力约束:")
    is_valid = rope_model.check_tension_constraints(test_tensions)
    print(f"张力约束满足: {is_valid}")
    
    print("\n测试张力统计:")
    stats = rope_model.get_tension_statistics(test_tensions)
    print(f"张力统计: {stats}")
    
    print("\n测试绳索角度计算:")
    h_angles, v_angles = rope_model.calculate_rope_angles(test_state)
    print(f"水平角度 (deg): {np.rad2deg(h_angles)}")
    print(f"垂直角度 (deg): {np.rad2deg(v_angles)}")

if __name__ == "__main__":
    test_rope_model()