"""
船体参数配置
"""

import numpy as np


class VesselParams:
    """船体物理参数"""
    def __init__(self):
        # 船体几何参数
        self.length = 25.0
        self.width = 10.0
        self.mass = 10000.0
        
        # 船体角位置（相对于中心）
        self.corners = np.array([
            [-self.length/2, -self.width/2],
            [self.length/2, -self.width/2],
            [-self.length/2, self.width/2],
            [self.length/2, self.width/2]
        ])
        
        # 转动惯量
        self.Izz = self.mass * (self.length**2 + self.width**2) / 12
        
        # 水动力附加质量系数
        self.added_mass_x = 0.1 * self.mass
        self.added_mass_y = 0.15 * self.mass
        self.added_mass_theta = 0.2 * self.Izz
        
        # 质量矩阵（包含附加质量）
        self.M11 = self.mass + self.added_mass_x
        self.M22 = self.mass + self.added_mass_y
        self.M33 = self.Izz + self.added_mass_theta
        self.M12 = 0.0
        self.M21 = 0.0
        
        # 锚点位置（全局坐标系，4个锚点）
        self.anchor_points = np.array([
            [-150.0, -150.0],   # 锚点1
            [150.0, -150.0],    # 锚点2
            [-150.0, 150.0],    # 锚点3
            [150.0, 150.0]      # 锚点4
        ])
        
        # 缆绳在船体上的附着点（相对于船体中心）
        self.rope_attach_points = np.array([
            [-self.length/2, -self.width/2],  # 左前
            [self.length/2, -self.width/2],   # 右前
            [-self.length/2, self.width/2],   # 左后
            [self.length/2, self.width/2]     # 右后
        ])
        
        # 最大速度限制
        self.max_velocity = 2.0  # m/s
        self.max_angular_velocity = 1.0  # rad/s
        
        # 缆绳刚度
        self.rope_stiffness = 1e6


vessel_params = VesselParams()
