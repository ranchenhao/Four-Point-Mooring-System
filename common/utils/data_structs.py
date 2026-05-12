"""
数据结构定义
用于控制模块和通信协议
"""

from enum import Enum
from typing import Dict, Tuple, List, Optional
import numpy as np
from dataclasses import dataclass


class ControlMode(Enum):
    """控制模式枚举"""
    MANUAL = "manual"
    AUTO = "auto"


@dataclass
class SensorData:
    """传感器数据结构"""
    gps_x: float
    gps_y: float
    gps_theta: float
    imu_accel_x: float
    imu_accel_y: float
    imu_omega: float
    angles: np.ndarray
    rope_lengths: np.ndarray
    timestamp: float


@dataclass
class PathWaypoint:
    """路径点数据结构"""
    x: float
    y: float
    theta: float
    v: float = 0.5


@dataclass
class ControlTarget:
    """控制目标数据结构（速度模式无关）"""
    target_vx: float = 0.0
    target_vy: float = 0.0
    target_omega: float = 0.0


@dataclass
class ControlOutput:
    """控制输出数据结构"""
    motor_torques: np.ndarray
    estimated_state: np.ndarray
    error_covariance: np.ndarray
    rope_tensions: np.ndarray
    timestamp: float
    control_forces: np.ndarray = None


@dataclass
class ControllerStatus:
    """控制器状态"""
    is_running: bool
    current_mode: Optional[ControlMode] = None
    position_error: float = 0.0
    heading_error: float = 0.0
    control_output_magnitude: float = 0.0
