"""
控制器参数配置
"""

import numpy as np


class ControllerParams:
    """控制器参数"""
    def __init__(self):
        # PID控制器参数
        self.pid_x = {
            'kp': 5000.0,
            'ki': 100.0,
            'kd': 8000.0,
            'output_limit': 30000.0,
            'integral_limit': 50000.0
        }
        
        self.pid_y = {
            'kp': 5000.0,
            'ki': 100.0,
            'kd': 8000.0,
            'output_limit': 30000.0,
            'integral_limit': 50000.0
        }
        
        self.pid_theta = {
            'kp': 30000.0,
            'ki': 500.0,
            'kd': 50000.0,
            'output_limit': 100000.0,
            'integral_limit': 200000.0
        }
        
        # 电机参数
        self.motor_time_constant = 0.1
        self.motor_max_torque = 1000.0
        self.motor_max_speed = 2.0
        
        # 张力分配参数
        self.allocation_method = 'weighted_pseudo_inverse'
        self.allocation_weights = np.array([1.0, 1.0, 1.0, 1.0])
        self.force_allocation_threshold = 1e-6


controller_params = ControllerParams()
