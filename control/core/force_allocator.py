"""
绳索张力分配器
将期望的合力和力矩分配到四根绳索上，考虑约束条件
"""

import numpy as np
from typing import Tuple, Dict, Optional
from common.logger import get_logger
from config.vessel_params import vessel_params

log = get_logger(__name__)


class ForceAllocator:
    """力分配器基类"""

    def __init__(self, vessel_params_obj, method: str = 'pseudo_inverse',
                 rope_model=None, anchor_positions=None):
        """
        初始化力分配器

        参数:
            vessel_params_obj: 船体参数对象（必需）
            method: 分配方法 ('pseudo_inverse' 或 'quadratic_programming')
            rope_model: 绳索模型实例（可选，用于sensor_angle模式）
            anchor_positions: 锚点位置（用于anchor_point模式）
        """
        if vessel_params_obj is None:
            vessel_params_obj = vessel_params

        vp = vessel_params_obj
        self.rope_model = rope_model

        self.connection_points = vp.corners.copy()
        self.tension_min = vp.tension_min
        self.tension_max = vp.tension_max

        self.anchor_positions = anchor_positions if anchor_positions is not None else vp.anchor_points
        self.method = method

        self.weights = np.ones(4)

        self._rope_angles = None
        self._direction_source = None

        log.success(f"力分配器初始化完成，方法: {method}")
    
    def _compute_force_matrix(self, direction_source: str = 'sensor_angle'):
        """
        计算力影响矩阵

        参数:
            direction_source: 数据源选择
                - 'sensor_angle': 使用传感器角度数据（默认）
                - 'anchor_point': 使用锚点位置解算

        抛出:
            ValueError: 当指定模式但缺少必要数据时
        """
        self._direction_source = direction_source

        if direction_source == 'sensor_angle':
            if self.rope_model is None:
                raise ValueError("sensor_angle 模式需要 rope_model 实例")
            if self._rope_angles is None:
                raise ValueError("sensor_angle 模式需要有效的 rope_angles 数据")
            self._update_rope_directions_from_angles(self._rope_angles)

        elif direction_source == 'anchor_point':
            if self.anchor_positions is None:
                raise ValueError("anchor_point 模式需要 anchor_positions")
            self._compute_from_anchor_points()
        else:
            raise ValueError(f"未知的 direction_source: {direction_source}")

        self._build_force_matrix()
        log.debug(f"Force matrix computed, source: {direction_source}, directions:\n{self.rope_directions}")

    def _compute_from_anchor_points(self):
        """从锚点位置计算绳索方向"""
        rope_directions = []
        for i in range(4):
            corner = self.connection_points[i]
            anchor = self.anchor_positions[i]
            rope_dir = anchor[:2] - corner
            rope_dir = rope_dir / (np.linalg.norm(rope_dir) + 1e-10)
            rope_directions.append(rope_dir)
        self.rope_directions = np.array(rope_directions)

    def set_rope_angles(self, rope_angles: np.ndarray):
        """设置绳索角度数据用于sensor_angle模式"""
        self._rope_angles = rope_angles.copy()

    def clear_rope_angles(self):
        """清除绳索角度数据"""
        self._rope_angles = None
    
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
        horizontal_angles = rope_angles[:4]
        vertical_angles = rope_angles[4:]
        
        self.rope_directions = np.zeros((4, 2))
        for i in range(4):
            cos_h = np.cos(horizontal_angles[i])
            sin_h = np.sin(horizontal_angles[i])
            cos_v = np.cos(vertical_angles[i])
            
            self.rope_directions[i, 0] = cos_h * cos_v
            self.rope_directions[i, 1] = sin_h * cos_v
        
        self._build_force_matrix()
    
    def allocate(self, desired_force: np.ndarray, desired_moment: float,
             current_tensions: np.ndarray = None,
             direction_source: str = 'sensor_angle') -> np.ndarray:
        """
        分配力到绳索（基类方法，由子类实现）

        参数:
            desired_force: 期望合力 [Fx, Fy]
            desired_moment: 期望力矩 Mz
            current_tensions: 当前绳索张力
            direction_source: 数据源选择 'sensor_angle' 或 'anchor_point'

        返回:
            绳索张力分配 [T1, T2, T3, T4]
        """
        self._compute_force_matrix(direction_source)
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

    def __init__(self, vessel_params_obj, rope_model=None):
        super().__init__(vessel_params_obj, 'pseudo_inverse', rope_model)
        log.success("伪逆法力分配器初始化完成")

    def allocate(self, desired_force: np.ndarray, desired_moment: float,
                 current_tensions: np.ndarray = None,
                 direction_source: str = 'sensor_angle') -> np.ndarray:
        """使用伪逆法分配力"""
        self._compute_force_matrix(direction_source)
        desired_output = np.array([desired_force[0], desired_force[1], desired_moment])
        base_tensions = self.pseudo_inverse @ desired_output
        return self._apply_constraints(base_tensions, current_tensions)


class QuadraticProgrammingAllocator(PseudoInverseAllocator):
    """二次规划力分配器"""

    def __init__(self, vessel_params_obj, rope_model=None):
        super().__init__(vessel_params_obj, rope_model)
        self.method = 'quadratic_programming'
        self.moment_weight = 0.01
        log.success("二次规划力分配器初始化完成")

    def allocate(self, desired_force: np.ndarray, desired_moment: float,
                 current_tensions: np.ndarray = None,
                 direction_source: str = 'sensor_angle') -> np.ndarray:
        """使用二次规划分配力"""
        self._compute_force_matrix(direction_source)

        try:
            import scipy.optimize as opt
        except ImportError:
            desired_output = np.array([desired_force[0], desired_force[1], desired_moment])
            return self._apply_constraints(self.pseudo_inverse @ desired_output, current_tensions)

        if not self._is_force_feasible(desired_force, desired_moment):
            log.warning(f"QP跳过: 期望力矩 {desired_moment:.0f}N·m 超出可达工作空间")
            desired_output = np.array([desired_force[0], desired_force[1], desired_moment])
            return self._apply_constraints(self.pseudo_inverse @ desired_output, current_tensions)

        def objective(tensions):
            fx = np.sum(self.rope_directions[:, 0] * tensions)
            fy = np.sum(self.rope_directions[:, 1] * tensions)
            lever_x = self.lever_arms[:, 0]
            lever_y = self.lever_arms[:, 1]
            mz = np.sum((lever_x * self.rope_directions[:, 1] -
                       lever_y * self.rope_directions[:, 0]) * tensions)

            force_error = (fx - desired_force[0])**2 + (fy - desired_force[1])**2
            moment_error = (mz - desired_moment)**2
            tension_reg = 0.001 * np.sum(tensions**2)

            return force_error + self.moment_weight * moment_error + tension_reg

        bounds = [(self.tension_min, self.tension_max) for _ in range(4)]

        if current_tensions is not None:
            x0 = current_tensions
        else:
            desired_output = np.array([desired_force[0], desired_force[1], desired_moment])
            x0 = self.pseudo_inverse @ desired_output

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
            desired_output = np.array([desired_force[0], desired_force[1], desired_moment])
            return self._apply_constraints(self.pseudo_inverse @ desired_output, current_tensions)
    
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

    def __init__(self, method: str = 'weighted_pseudo_inverse', vessel_params_obj=None, rope_model=None):
        """
        初始化加权力分配器

        参数:
            method: 分配方法 ('weighted_pseudo_inverse' 或 'quadratic_programming')
            vessel_params_obj: 船体参数对象（必需）
            rope_model: 绳索模型实例（可选，用于sensor_angle模式）
        """
        if vessel_params_obj is None:
            raise ValueError("vessel_params_obj is required")

        self.method = method
        self.method_name = method

        if method == 'weighted_pseudo_inverse' or method == 'pseudo_inverse':
            self.allocator = PseudoInverseAllocator(vessel_params_obj, rope_model)
        elif method == 'quadratic_programming':
            self.allocator = QuadraticProgrammingAllocator(vessel_params_obj, rope_model)
        else:
            raise ValueError(f"不支持的分配方法: {method}")

        log.success(f"加权力分配器初始化完成，方法: {method}")

    def allocate(self, desired_force: np.ndarray, desired_moment: float,
                 current_tensions: np.ndarray = None,
                 rope_angles: np.ndarray = None,
                 direction_source: str = 'sensor_angle') -> Tuple[np.ndarray, Dict]:
        """
        分配力到绳索

        参数:
            desired_force: 期望合力 [Fx, Fy]
            desired_moment: 期望力矩 Mz
            current_tensions: 当前绳索张力
            rope_angles: 绳索角度数组 (8元素)，用于sensor_angle模式
            direction_source: 数据源选择 'sensor_angle' 或 'anchor_point'

        返回:
            tensions: 绳索张力分配
            validation: 验证结果
        """
        if rope_angles is not None:
            self.allocator.set_rope_angles(rope_angles)
        else:
            self.allocator.clear_rope_angles()

        tensions = self.allocator.allocate(desired_force, desired_moment, current_tensions, direction_source)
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