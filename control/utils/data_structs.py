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
    vx: float = 0.0
    vy: float = 0.0
    omega: float = 0.0


@dataclass
class ControlTarget:
    """控制目标数据结构"""
    mode: ControlMode
    path_waypoints: Optional[List[PathWaypoint]] = None
    target_velocity: Optional[float] = None
    manual_velocity_cmd: Optional[np.ndarray] = None
    manual_heading_cmd: Optional[float] = None


@dataclass
class ControlOutput:
    """控制输出数据结构"""
    motor_torques: np.ndarray
    estimated_state: np.ndarray
    error_covariance: np.ndarray
    rope_tensions: np.ndarray
    timestamp: float


@dataclass
class PathTrackingOutput:
    """路径追踪输出"""
    target_x: float
    target_y: float
    target_theta: float
    target_vx: float
    target_vy: float
    target_omega: float
    lookahead_index: int
    distance_to_path: float


@dataclass
class ControllerStatus:
    """控制器状态"""
    is_running: bool
    current_mode: ControlMode
    position_error: float
    heading_error: float
    control_output_magnitude: float
