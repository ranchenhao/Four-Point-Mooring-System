"""
船体参数配置
"""

import numpy as np


class VesselParams:
    """船体物理参数"""
    def __init__(self):
        self._init_geometry()
        self._init_mass_matrix()
        self._init_anchor_positions()
        self._init_winch_params()
        self._init_rope_params()
        self._init_damping_params()
        self._init_limits()

    def _init_geometry(self):
        """船体几何参数"""
        self.length = 25.0
        self.width = 10.0
        self.mass = 10000.0

        self.corners = np.array([
            [-self.length/2, -self.width/2],
            [self.length/2, -self.width/2],
            [-self.length/2, self.width/2],
            [self.length/2, self.width/2]
        ])

    def _init_mass_matrix(self):
        """质量矩阵"""
        self.Izz = self.mass * (self.length**2 + self.width**2) / 12

        self.added_mass_x = 0.1 * self.mass
        self.added_mass_y = 0.15 * self.mass
        self.added_mass_theta = 0.2 * self.Izz

        self.M11 = self.mass + self.added_mass_x
        self.M22 = self.mass + self.added_mass_y
        self.M33 = self.Izz + self.added_mass_theta
        self.M12 = 0.0
        self.M21 = 0.0

    def _init_anchor_positions(self):
        """锚点位置（全局坐标系，4个锚点）"""
        self.anchor_points = np.array([
            [-150.0, -150.0],
            [150.0, -150.0],
            [-150.0, 150.0],
            [150.0, 150.0]
        ])

        self.rope_attach_points = np.array([
            [-self.length/2, -self.width/2],
            [self.length/2, -self.width/2],
            [-self.length/2, self.width/2],
            [self.length/2, self.width/2]
        ])

    def _init_winch_params(self):
        """绞车参数"""
        self.winch_drum_radius = 0.5
        self.motor_torque_max = 10000.0
        self.motor_torque_min = 0.0

    def _init_rope_params(self):
        """绳索参数"""
        self.rope_anchor_depth = 10.0
        self.rope_anchor_offset = 150.0
        self.rope_stiffness = 5000   # 进一步减小刚度
        self.rope_damping = 1e5

        self.tension_min = 0.0
        self.tension_max = 50000.0

        self.anchor_positions_3d = np.array([
            [-self.rope_anchor_offset, -self.rope_anchor_offset, -self.rope_anchor_depth],
            [self.rope_anchor_offset, -self.rope_anchor_offset, -self.rope_anchor_depth],
            [-self.rope_anchor_offset, self.rope_anchor_offset, -self.rope_anchor_depth],
            [self.rope_anchor_offset, self.rope_anchor_offset, -self.rope_anchor_depth]
        ])

    def _init_damping_params(self):
        """阻尼参数"""
        self.linear_damping_x = 10000.0   # 大幅增大
        self.linear_damping_y = 10000.0   # 大幅增大
        self.quadratic_damping_x = 2000.0  # 增大
        self.quadratic_damping_y = 2000.0  # 增大
        self.linear_damping_theta = 50000.0  # 大幅增大
        self.directional_damping_x = 1000.0  # 增大
        self.directional_damping_y = 1000.0  # 增大

    def _init_limits(self):
        """限制参数"""
        self.max_velocity = 2.0
        self.max_angular_velocity = 1.0


vessel_params = VesselParams()
