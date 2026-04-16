"""
绳索张力分配器
将期望的合力和力矩分配到四根绳索上，考虑约束条件
"""

import numpy as np
from typing import Tuple, Dict
from config.params import vessel_params, rope_params

class ForceAllocator:
    """力分配器基类"""
    
    def __init__(self, rope_model=None):
        """初始化力分配器"""
        self.rope_model = rope_model
        
        if rope_model is not None:
            from config.params import vessel_params, rope_params
            self.connection_points = vessel_params.corners
            self.tension_min = rope_params.min_tension
            self.tension_max = rope_params.max_tension
            self._compute_force_matrix()
        else:
            from config.params import vessel_params, rope_params
            self.connection_points = vessel_params.corners
            self.tension_min = rope_params.min_tension
            self.tension_max = rope_params.max_tension
        
        print("力分配器初始化完成")
    
    def _update_rope_directions_from_angles(self, filtered_angles: np.ndarray):
        """从角度传感器数据更新绳索方向"""
        horizontal_angles = filtered_angles[::2]  # [h0,h1,h2,h3]
        vertical_angles = filtered_angles[1::2]    # [v0,v1,v2,v3]
        
        self.rope_directions = np.zeros((4, 2))
        for i in range(4):
            cos_h = np.cos(horizontal_angles[i])
            sin_h = np.sin(horizontal_angles[i])
            cos_v = np.cos(vertical_angles[i])
            
            self.rope_directions[i, 0] = cos_h * cos_v
            self.rope_directions[i, 1] = sin_h * cos_v
        
        self._recompute_force_matrix()
    
    def _recompute_force_matrix(self):
        """重新计算力影响矩阵（供子类重写）"""
        pass

class PseudoInverseAllocator(ForceAllocator):
    """伪逆法力分配器"""
    
    def __init__(self, weights: np.ndarray = None, rope_model=None):
        """
        初始化伪逆法力分配器
        
        参数:
            weights: 绳索权重数组
            rope_model: 绳索模型实例（可选）
        """
        self.rope_model = rope_model
        self.connection_points = vessel_params.corners
        self.tension_min = rope_params.min_tension
        self.tension_max = rope_params.max_tension
        
        if weights is None:
            weights = np.ones(4)
        
        self.weights = weights / np.sum(weights)
        self.method = 'pseudo_inverse'
        
        self._compute_force_matrix()
        
        print("伪逆法力分配器初始化完成")
    
    def _compute_force_matrix(self):
        """计算力影响矩阵"""
        if self.rope_model is not None:
            directions_2d = self.rope_model.get_rope_directions_2d(
                use_angle_sensor=False, filtered_angles=None
            )
            self.rope_directions = directions_2d
        else:
            from config.params import rope_params
            rope_directions = []
            for i in range(4):
                corner = self.connection_points[i]
                anchor = rope_params.anchor_positions[i]
                rope_dir = anchor[:2] - corner
                rope_dir = rope_dir / (np.linalg.norm(rope_dir) + 1e-10)
                rope_directions.append(rope_dir)
            self.rope_directions = np.array(rope_directions)
        
        self.lever_arms = self.connection_points
        self.force_matrix = np.zeros((3, 4))
        
        for i in range(4):
            dir_x = self.rope_directions[i, 0]
            dir_y = self.rope_directions[i, 1]
            
            self.force_matrix[0, i] = dir_x
            self.force_matrix[1, i] = dir_y
            
            r_x = self.lever_arms[i, 0]
            r_y = self.lever_arms[i, 1]
            self.force_matrix[2, i] = r_x * dir_y - r_y * dir_x
        
        W = np.diag(self.weights)
        self.weighted_matrix = self.force_matrix @ W
        self.pseudo_inverse = np.linalg.pinv(self.weighted_matrix)
    
    def allocate(self, desired_force: np.ndarray, desired_moment: float, 
                 current_tensions: np.ndarray = None) -> np.ndarray:
        """
        分配力到绳索
        
        参数:
            desired_force: 期望合力 [Fx, Fy]
            desired_moment: 期望力矩 Mz
            current_tensions: 当前绳索张力（用于抗积分饱和）
            
        返回:
            绳索张力分配 [T1, T2, T3, T4]
        """
        desired_output = np.array([desired_force[0], desired_force[1], desired_moment])
        
        base_tensions = self.pseudo_inverse @ desired_output
        
        tensions = self._apply_constraints(base_tensions, current_tensions)
        
        return tensions
    
    def _recompute_force_matrix(self):
        """重新计算力影响矩阵"""
        self.lever_arms = self.connection_points
        self.force_matrix = np.zeros((3, 4))
        
        for i in range(4):
            dir_x = self.rope_directions[i, 0]
            dir_y = self.rope_directions[i, 1]
            
            self.force_matrix[0, i] = dir_x
            self.force_matrix[1, i] = dir_y
            
            r_x = self.lever_arms[i, 0]
            r_y = self.lever_arms[i, 1]
            self.force_matrix[2, i] = r_x * dir_y - r_y * dir_x
        
        W = np.diag(self.weights)
        self.weighted_matrix = self.force_matrix @ W
        self.pseudo_inverse = np.linalg.pinv(self.weighted_matrix)
    
    def _apply_constraints(self, tensions: np.ndarray, current_tensions: np.ndarray = None) -> np.ndarray:
        """
        应用约束条件
        
        参数:
            tensions: 基础张力
            current_tensions: 当前张力
            
        返回:
            满足约束的张力
        """
        # 张力上下限
        tensions = np.clip(tensions, self.tension_min, self.tension_max)
        
        # 处理积分饱和（如果提供当前张力）
        if current_tensions is not None:
            # 限制张力变化率
            max_change_rate = 0.1 * self.tension_max
            tension_changes = tensions - current_tensions
            large_changes = np.abs(tension_changes) > max_change_rate
            
            if np.any(large_changes):
                # 平滑张力变化
                tensions[large_changes] = current_tensions[large_changes] + \
                                        np.sign(tension_changes[large_changes]) * max_change_rate
        
        return tensions
    
    def validate_allocation(self, tensions: np.ndarray, desired_force: np.ndarray, 
                           desired_moment: float) -> Dict:
        """
        验证分配结果
        
        参数:
            tensions: 分配的张力
            desired_force: 期望合力
            desired_moment: 期望力矩
            
        返回:
            验证结果字典
        """
        actual_fx = np.sum(self.rope_directions[:, 0] * tensions)
        actual_fy = np.sum(self.rope_directions[:, 1] * tensions)
        actual_force = np.array([actual_fx, actual_fy])
        
        lever_x = self.lever_arms[:, 0]
        lever_y = self.lever_arms[:, 1]
        actual_moment = np.sum((lever_x * self.rope_directions[:, 1] - lever_y * self.rope_directions[:, 0]) * tensions)
        
        force_error = np.linalg.norm(actual_force - desired_force)
        moment_error = abs(actual_moment - desired_moment)
        
        tension_constraints = {
            'min_ok': np.all(tensions >= self.tension_min),
            'max_ok': np.all(tensions <= self.tension_max),
            'sum_tension': np.sum(tensions)
        }
        
        return {
            'force_error': force_error,
            'moment_error': moment_error,
            'force_mismatch_ratio': force_error / (np.linalg.norm(desired_force) + 1e-6),
            'moment_mismatch_ratio': moment_error / (abs(desired_moment) + 1e-6),
            'tensions': tensions,
            'constraints': tension_constraints
        }

class QuadraticProgrammingAllocator(ForceAllocator):
    """二次规划力分配器"""
    
    def __init__(self, weights: np.ndarray = None, rope_model=None):
        """
        初始化二次规划力分配器
        
        参数:
            weights: 绳索权重数组
            rope_model: 绳索模型实例（可选）
        """
        self.rope_model = rope_model
        self.connection_points = vessel_params.corners
        self.tension_min = rope_params.min_tension
        self.tension_max = rope_params.max_tension
        self.method = 'quadratic_programming'
        
        if weights is None:
            weights = np.ones(4)
        
        self.weights = weights
        
        self._compute_force_matrix()
        
        self._fallback_allocator = PseudoInverseAllocator(self.weights, rope_model)
        
        print("二次规划力分配器初始化完成")
    
    def _compute_force_matrix(self):
        """计算力影响矩阵"""
        if self.rope_model is not None:
            directions_2d = self.rope_model.get_rope_directions_2d(
                use_angle_sensor=False, filtered_angles=None
            )
            self.rope_directions = directions_2d
        else:
            from config.params import rope_params
            rope_directions = []
            for i in range(4):
                corner = self.connection_points[i]
                anchor = rope_params.anchor_positions[i]
                rope_dir = anchor[:2] - corner
                rope_dir = rope_dir / (np.linalg.norm(rope_dir) + 1e-10)
                rope_directions.append(rope_dir)
            self.rope_directions = np.array(rope_directions)
        
        self.lever_arms = self.connection_points
        self.force_matrix = np.zeros((3, 4))
        
        for i in range(4):
            dir_x = self.rope_directions[i, 0]
            dir_y = self.rope_directions[i, 1]
            
            self.force_matrix[0, i] = dir_x
            self.force_matrix[1, i] = dir_y
            
            r_x = self.lever_arms[i, 0]
            r_y = self.lever_arms[i, 1]
            self.force_matrix[2, i] = r_x * dir_y - r_y * dir_x
    
    def _recompute_force_matrix(self):
        """重新计算力影响矩阵"""
        self.lever_arms = self.connection_points
        self.force_matrix = np.zeros((3, 4))
        
        for i in range(4):
            dir_x = self.rope_directions[i, 0]
            dir_y = self.rope_directions[i, 1]
            
            self.force_matrix[0, i] = dir_x
            self.force_matrix[1, i] = dir_y
            
            r_x = self.lever_arms[i, 0]
            r_y = self.lever_arms[i, 1]
            self.force_matrix[2, i] = r_x * dir_y - r_y * dir_x
    
    def validate_allocation(self, tensions: np.ndarray, desired_force: np.ndarray, 
                           desired_moment: float) -> Dict:
        """验证分配结果"""
        actual_fx = np.sum(self.rope_directions[:, 0] * tensions)
        actual_fy = np.sum(self.rope_directions[:, 1] * tensions)
        actual_force = np.array([actual_fx, actual_fy])
        
        lever_x = self.lever_arms[:, 0]
        lever_y = self.lever_arms[:, 1]
        actual_moment = np.sum((lever_x * self.rope_directions[:, 1] - lever_y * self.rope_directions[:, 0]) * tensions)
        
        force_error = np.linalg.norm(actual_force - desired_force)
        moment_error = abs(actual_moment - desired_moment)
        
        tension_constraints = {
            'min_ok': np.all(tensions >= self.tension_min),
            'max_ok': np.all(tensions <= self.tension_max),
            'sum_tension': np.sum(tensions)
        }
        
        return {
            'force_error': force_error,
            'moment_error': moment_error,
            'force_mismatch_ratio': force_error / (np.linalg.norm(desired_force) + 1e-6),
            'moment_mismatch_ratio': moment_error / (abs(desired_moment) + 1e-6),
            'tensions': tensions,
            'constraints': tension_constraints
        }
    
    def allocate(self, desired_force: np.ndarray, desired_moment: float, 
                 current_tensions: np.ndarray = None,
                 use_angle_sensor: bool = False,
                 filtered_angles: np.ndarray = None) -> np.ndarray:
        """
        使用二次规划分配力到绳索
        
        参数:
            desired_force: 期望合力 [Fx, Fy]
            desired_moment: 期望力矩 Mz
            current_tensions: 当前绳索张力
            use_angle_sensor: 是否使用角度传感器计算绳索方向
            filtered_angles: 滤波后的角度数组 (8元素)
            
        返回:
            绳索张力分配 [T1, T2, T3, T4]
        """
        if use_angle_sensor and filtered_angles is not None:
            self._update_rope_directions_from_angles(filtered_angles)
        
        try:
            import scipy.optimize as opt
        except ImportError:
            print("警告：未安装scipy，回退到伪逆法")
            fallback_allocator = PseudoInverseAllocator(self.weights, self.rope_model)
            return fallback_allocator.allocate(desired_force, desired_moment, current_tensions)
        
        # 目标函数最小化
        def objective(tensions):
            # 最小化张力与目标张力的偏差
            target_tensions = self._compute_target_tensions(desired_force, desired_moment)
            return np.sum(self.weights * (tensions - target_tensions)**2)
        
        # 约束条件
        constraints = [
            {'type': 'ineq', 'fun': lambda t: t - self.tension_min},  # T >= T_min
            {'type': 'ineq', 'fun': lambda t: self.tension_max - t}   # T <= T_max
        ]
        
        # 初始猜测
        if current_tensions is not None:
            x0 = current_tensions
        else:
            x0 = np.ones(4) * (self.tension_min + self.tension_max) / 2
        
        # 求解二次规划
        result = opt.minimize(
            objective, x0, method='SLSQP',
            constraints=constraints,
            bounds=[(self.tension_min, self.tension_max) for _ in range(4)]
        )
        
        if result.success:
            return result.x
        else:
            print(f"QP求解失败: {result.message}")
            # 回退到伪逆法
            fallback_allocator = PseudoInverseAllocator(self.weights)
            return fallback_allocator.allocate(desired_force, desired_moment, current_tensions)
    
    def _compute_target_tensions(self, desired_force: np.ndarray, desired_moment: float) -> np.ndarray:
        """计算目标张力"""
        return self._fallback_allocator.allocate(desired_force, desired_moment, None)

class WeightedForceAllocator:
    """加权力分配器"""
    
    def __init__(self, method: str = 'weighted_pseudo_inverse', weights: np.ndarray = None, rope_model=None):
        """
        初始化加权力分配器
        
        参数:
            method: 分配方法 ('weighted_pseudo_inverse' 或 'quadratic_programming')
            weights: 绳索权重
            rope_model: 绳索模型实例（可选）
        """
        self.method = method
        self.method_name = method
        
        if method == 'weighted_pseudo_inverse':
            self.allocator = PseudoInverseAllocator(weights, rope_model)
        elif method == 'quadratic_programming':
            self.allocator = QuadraticProgrammingAllocator(weights, rope_model)
        else:
            raise ValueError(f"不支持的分配方法: {method}")
        
        print(f"加权力分配器初始化完成，方法: {method}")
    
    def allocate(self, desired_force: np.ndarray, desired_moment: float, 
                 current_tensions: np.ndarray = None,
                 use_angle_sensor: bool = False,
                 filtered_angles: np.ndarray = None) -> Tuple[np.ndarray, Dict]:
        """
        分配力到绳索
        
        参数:
            desired_force: 期望合力 [Fx, Fy]
            desired_moment: 期望力矩 Mz
            current_tensions: 当前绳索张力
            use_angle_sensor: 是否使用角度传感器计算绳索方向
            filtered_angles: 滤波后的角度数组 (8元素)
            
        返回:
            tensions: 绳索张力分配
            validation: 验证结果
        """
        # 调用底层分配器
        tensions = self.allocator.allocate(
            desired_force, desired_moment, current_tensions,
            use_angle_sensor, filtered_angles
        )
        
        # 验证结果
        validation = self.allocator.validate_allocation(tensions, desired_force, desired_moment)
        
        return tensions, validation
    
    def get_allocator_info(self) -> Dict:
        """获取分配器信息"""
        return {
            'method': self.method_name,
            'weights': self.allocator.weights,
            'tension_limits': (self.allocator.tension_min, self.allocator.tension_max),
            'force_matrix': self.allocator.force_matrix if hasattr(self.allocator, 'force_matrix') else None
        }

def test_force_allocator():
    """测试力分配器"""
    print("=== 力分配器测试 ===")
    
    # 创建分配器
    allocator = WeightedForceAllocator('weighted_pseudo_inverse')
    
    # 测试不同工况
    test_cases = [
        # (期望合力, 期望力矩)
        ([1000, 500], 5000),      # 基本工况
        ([5000, 2000], 20000),     # 大力工况
        ([0, 0], 10000),           # 纯力矩工况
        ([3000, -1000], -8000),    # 不平衡工况
        ([10000, 5000], 50000),    # 极限工况
    ]
    
    print("\n测试力分配性能:")
    for i, (force, moment) in enumerate(test_cases):
        print(f"\n测试案例 {i+1}: F={force}, M={moment}")
        
        # 分配力
        tensions, validation = allocator.allocate(np.array(force), moment)
        
        print(f"分配张力: {tensions}")
        print(f"约束检查: Min={np.min(tensions):.1f}, Max={np.max(tensions):.1f}")
        print(f"力误差: {validation['force_error']:.1f}N")
        print(f"力矩误差: {validation['moment_error']:.1f}N·m")
        print(f"不匹配比例: {validation['force_mismatch_ratio']:.3f}")
        
        # 检查是否满足约束
        if not validation['constraints']['min_ok'] or not validation['constraints']['max_ok']:
            print("警告：张力约束未满足!")
    
    # 测试Qp分配器
    print("\n\n测试二次规划分配器:")
    qp_allocator = WeightedForceAllocator('quadratic_programming')
    
    force, moment = [2000, 1000], 15000
    tensions_qp, validation_qp = qp_allocator.allocate(np.array(force), moment)
    
    print(f"QP分配张力: {tensions_qp}")
    print(f"力误差: {validation_qp['force_error']:.1f}N")
    print(f"力矩误差: {validation_qp['moment_error']:.1f}N·m")
    
    # 获取分配器信息
    print("\n分配器信息:")
    info = allocator.get_allocator_info()
    for key, value in info.items():
        print(f"  {key}: {value}")

if __name__ == "__main__":
    test_force_allocator()