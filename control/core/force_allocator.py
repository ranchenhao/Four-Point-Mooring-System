"""
绳索张力分配器
将期望的合力和力矩分配到四根绳索上，考虑约束条件
"""

import numpy as np
from typing import Tuple, Dict, TYPE_CHECKING
from common.logger import get_logger

if TYPE_CHECKING:
    from ..dynamics.rope_model import RopeModel

log = get_logger(__name__)


class ForceAllocator:
    """力分配器基类"""
    
    def __init__(self, weights: np.ndarray = None, rope_model=None, method: str = 'pseudo_inverse',
                 connection_points=None, tension_limits=None, anchor_positions=None):
        """
        初始化力分配器
        
        参数:
            weights: 绳索权重数组
            rope_model: 绳索模型实例（可选）
            method: 分配方法 ('pseudo_inverse' 或 'quadratic_programming')
            connection_points: 绳索连接点坐标
            tension_limits: 张力限制 (min, max)
            anchor_positions: 锚点位置（当rope_model为None时使用）
        """
        self.rope_model = rope_model
        
        if connection_points is None:
            connection_points = np.array([
                [-12.5, -5.0],
                [12.5, -5.0],
                [-12.5, 5.0],
                [12.5, 5.0]
            ])
        self.connection_points = connection_points
        
        if tension_limits is None:
            tension_limits = (0.0, 50000.0)
        self.tension_min = tension_limits[0]
        self.tension_max = tension_limits[1]
        
        self.anchor_positions = anchor_positions
        self.method = method
        
        if weights is None:
            weights = np.ones(4)
        
        self.weights = weights / np.sum(weights)
        
        self._compute_force_matrix()
        
        log.success(f"力分配器初始化完成，方法: {method}")
    
    def _compute_force_matrix(self):
        """计算力影响矩阵"""
        if self.rope_model is not None:
            directions_2d = self.rope_model.get_rope_directions_2d()
            self.rope_directions = directions_2d
        else:
            if self.anchor_positions is not None:
                rope_directions = []
                for i in range(4):
                    corner = self.connection_points[i]
                    anchor = self.anchor_positions[i]
                    rope_dir = anchor[:2] - corner
                    rope_dir = rope_dir / (np.linalg.norm(rope_dir) + 1e-10)
                    rope_directions.append(rope_dir)
                self.rope_directions = np.array(rope_directions)
            else:
                self.rope_directions = np.array([
                    [1.0, 0.0],
                    [0.0, 1.0],
                    [-1.0, 0.0],
                    [0.0, -1.0]
                ])
        
        self._build_force_matrix()
    
    def _build_force_matrix(self):
        """构建力影响矩阵"""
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
    
    def _update_rope_directions_from_angles(self, rope_angles: np.ndarray):
        """从角度传感器数据更新绳索方向"""
        horizontal_angles = rope_angles[::2]
        vertical_angles = rope_angles[1::2]
        
        self.rope_directions = np.zeros((4, 2))
        for i in range(4):
            cos_h = np.cos(horizontal_angles[i])
            sin_h = np.sin(horizontal_angles[i])
            cos_v = np.cos(vertical_angles[i])
            
            self.rope_directions[i, 0] = cos_h * cos_v
            self.rope_directions[i, 1] = sin_h * cos_v
        
        self._build_force_matrix()
    
    def allocate(self, desired_force: np.ndarray, desired_moment: float, 
                 current_tensions: np.ndarray = None) -> np.ndarray:
        """
        分配力到绳索（基类方法，由子类实现）
        
        参数:
            desired_force: 期望合力 [Fx, Fy]
            desired_moment: 期望力矩 Mz
            current_tensions: 当前绳索张力
            
        返回:
            绳索张力分配 [T1, T2, T3, T4]
        """
        raise NotImplementedError("子类必须实现allocate方法")
    
    def _apply_constraints(self, tensions: np.ndarray, current_tensions: np.ndarray = None) -> np.ndarray:
        """应用约束条件"""
        tensions = np.clip(tensions, self.tension_min, self.tension_max)
        
        if current_tensions is not None:
            max_change_rate = 0.1 * self.tension_max
            tension_changes = tensions - current_tensions
            large_changes = np.abs(tension_changes) > max_change_rate
            
            if np.any(large_changes):
                tensions[large_changes] = current_tensions[large_changes] + \
                                        np.sign(tension_changes[large_changes]) * max_change_rate
        
        return tensions
    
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
        
        return {
            'force_error': force_error,
            'moment_error': moment_error,
            'force_mismatch_ratio': force_error / (np.linalg.norm(desired_force) + 1e-6),
            'moment_mismatch_ratio': moment_error / (abs(desired_moment) + 1e-6),
            'tensions': tensions,
            'constraints': {
                'min_ok': np.all(tensions >= self.tension_min),
                'max_ok': np.all(tensions <= self.tension_max),
                'sum_tension': np.sum(tensions)
            }
        }


class PseudoInverseAllocator(ForceAllocator):
    """伪逆法力分配器"""
    
    def __init__(self, weights: np.ndarray = None, rope_model=None):
        super().__init__(weights, rope_model, 'pseudo_inverse')
        log.success("伪逆法力分配器初始化完成")
    
    def allocate(self, desired_force: np.ndarray, desired_moment: float, 
                 current_tensions: np.ndarray = None) -> np.ndarray:
        """使用伪逆法分配力"""
        desired_output = np.array([desired_force[0], desired_force[1], desired_moment])
        base_tensions = self.pseudo_inverse @ desired_output
        return self._apply_constraints(base_tensions, current_tensions)


class QuadraticProgrammingAllocator(PseudoInverseAllocator):
    """二次规划力分配器"""
    
    def __init__(self, weights: np.ndarray = None, rope_model=None):
        super().__init__(weights, rope_model)
        self.method = 'quadratic_programming'
        self.moment_weight = 0.01
        log.success("二次规划力分配器初始化完成")
    
    def allocate(self, desired_force: np.ndarray, desired_moment: float, 
                 current_tensions: np.ndarray = None) -> np.ndarray:
        """使用二次规划分配力"""
        try:
            import scipy.optimize as opt
        except ImportError:
            return super().allocate(desired_force, desired_moment, current_tensions)
        
        if not self._is_force_feasible(desired_force, desired_moment):
            log.warning(f"QP跳过: 期望力矩 {desired_moment:.0f}N·m 超出可达工作空间")
            return super().allocate(desired_force, desired_moment, current_tensions)
        
        def objective(tensions):
            fx = np.sum(self.rope_directions[:, 0] * tensions)
            fy = np.sum(self.rope_directions[:, 1] * tensions)
            lever_x = self.lever_arms[:, 0]
            lever_y = self.lever_arms[:, 1]
            mz = np.sum((lever_x * self.rope_directions[:, 1] - 
                       lever_y * self.rope_directions[:, 0]) * tensions)
            
            force_error = (fx - desired_force[0])**2 + (fy - desired_force[1])**2
            moment_error = (mz - desired_moment)**2
            
            return force_error + self.moment_weight * moment_error
        
        bounds = [(self.tension_min, self.tension_max) for _ in range(4)]
        
        if current_tensions is not None:
            x0 = current_tensions
        else:
            x0 = np.ones(4) * (self.tension_min + self.tension_max) / 2
        
        result = opt.minimize(
            objective, x0, method='SLSQP',
            bounds=bounds
        )
        
        if result.success:
            return result.x
        else:
            if "bounds" in result.message.lower():
                log.warning("QP失败: 请求的力矩超出可达工作空间")
            else:
                log.error(f"QP求解失败: {result.message}")
            return super().allocate(desired_force, desired_moment, current_tensions)
    
    def _is_force_feasible(self, desired_force: np.ndarray, desired_moment: float) -> bool:
        """检查期望力矩是否在工作空间内"""
        max_lever = np.max(np.linalg.norm(self.lever_arms, axis=1))
        max_feasible_moment = self.tension_max * max_lever * 4
        return abs(desired_moment) < max_feasible_moment
    
    def _compute_target_tensions(self, desired_force: np.ndarray, desired_moment: float) -> np.ndarray:
        """计算目标张力"""
        return self._allocate_pseudo_inverse(desired_force, desired_moment)
    
    def _allocate_pseudo_inverse(self, desired_force: np.ndarray, desired_moment: float) -> np.ndarray:
        """伪逆法分配（内部使用）"""
        desired_output = np.array([desired_force[0], desired_force[1], desired_moment])
        return self.pseudo_inverse @ desired_output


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
        
        log.success(f"加权力分配器初始化完成，方法: {method}")
    
    def allocate(self, desired_force: np.ndarray, desired_moment: float, 
                 current_tensions: np.ndarray = None,
                 rope_angles: np.ndarray = None) -> Tuple[np.ndarray, Dict]:
        """
        分配力到绳索
        
        参数:
            desired_force: 期望合力 [Fx, Fy]
            desired_moment: 期望力矩 Mz
            current_tensions: 当前绳索张力
            rope_angles: 绳索角度数组 (8元素)，如果为None则使用锚点位置计算方向
            
        返回:
            tensions: 绳索张力分配
            validation: 验证结果
        """
        if rope_angles is not None:
            self.allocator._update_rope_directions_from_angles(rope_angles)
        
        tensions = self.allocator.allocate(desired_force, desired_moment, current_tensions)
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
    log.info("=== 力分配器测试 ===")
    
    allocator = WeightedForceAllocator('weighted_pseudo_inverse')
    
    test_cases = [
        ([1000, 500], 5000),
        ([5000, 2000], 20000),
        ([0, 0], 10000),
        ([3000, -1000], -8000),
        ([10000, 5000], 50000),
    ]
    
    log.info("测试力分配性能:")
    for i, (force, moment) in enumerate(test_cases):
        log.debug(f"测试案例 {i+1}: F={force}, M={moment}")
        tensions, validation = allocator.allocate(np.array(force), moment)
        log.debug(f"分配张力: {tensions}")
        log.debug(f"约束检查: Min={np.min(tensions):.1f}, Max={np.max(tensions):.1f}")
        log.debug(f"力误差: {validation['force_error']:.1f}N")
        log.debug(f"力矩误差: {validation['moment_error']:.1f}N·m")
    
    log.info("测试二次规划分配器:")
    qp_allocator = WeightedForceAllocator('quadratic_programming')
    force, moment = [2000, 1000], 15000
    tensions_qp, validation_qp = qp_allocator.allocate(np.array(force), moment)
    log.debug(f"QP分配张力: {tensions_qp}")


if __name__ == "__main__":
    test_force_allocator()