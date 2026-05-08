"""
Control Module - 船舶定位控制系统
提供纯逻辑计算的控制算法，不依赖硬件IO或网络通信
"""

from .core.control_engine import (
    ControlEngine,
    ControlMode,
    SensorData,
    PathWaypoint,
    ControlTarget,
    ControlOutput,
    ControllerStatus
)
from .core.path_tracker import (
    PathTracker,
    PathTrackingOutput
)

__all__ = [
    'ControlEngine',
    'ControlMode',
    'SensorData',
    'PathWaypoint',
    'ControlTarget',
    'ControlOutput',
    'ControllerStatus',
    'PathTracker',
    'PathTrackingOutput',
]
