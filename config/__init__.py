"""
配置管理模块
集中管理所有系统参数
"""

from .vessel_params import vessel_params
from .sensor_params import sensor_params
from .controller_params import controller_params
from .communication_params import communication_params
from .database_params import database_params

__all__ = [
    'vessel_params',
    'sensor_params',
    'controller_params',
    'communication_params',
    'database_params'
]
