"""
控制模块统一接口
对外提供清晰、易用的调用接口
"""

import numpy as np
from typing import Dict, Optional, List
from ..utils.data_structs import (
    ControlMode, SensorData, PathWaypoint, ControlTarget, 
    ControlOutput, ControllerStatus
)
from ..core.controller_engine import ControllerEngine
from ..core.path_tracker import PathTracker


class ControlAPI:
    """
    控制模块统一接口
    
    设计原则：
    - 纯逻辑计算，无硬件依赖
    - 状态less或仅维护控制所需内部状态
    - 线程安全（多线程环境调用）
    """
    
    def __init__(self, config: Dict):
        """
        初始化控制模块
        
        参数:
            config: 控制器配置字典
        """
        self.config = config
        self.engine = ControllerEngine(config)
        self.is_initialized = False
    
    def initialize(self, initial_state: np.ndarray) -> None:
        """
        初始化控制器状态
        
        参数:
            initial_state: 初始状态 [x, y, theta, vx, vy, omega]
        """
        self.engine.initialize(initial_state)
        self.is_initialized = True
    
    def reset(self) -> None:
        """
        重置控制器状态（模式切换时调用）
        """
        self.engine.reset()
    
    def compute_control(
        self, 
        sensor_data: SensorData, 
        control_target: ControlTarget
    ) -> ControlOutput:
        """
        计算控制输出（核心接口）
        
        参数:
            sensor_data: 传感器原始数据
            control_target: 控制目标（自动/手动）
            
        返回:
            ControlOutput: 控制输出对象
        """
        if not self.is_initialized:
            raise RuntimeError("ControlAPI not initialized. Call initialize() first.")
        
        return self.engine.compute_control(sensor_data, control_target)
    
    def get_controller_status(self) -> ControllerStatus:
        """
        获取控制器状态
        
        返回:
            ControllerStatus: 控制器状态对象
        """
        return self.engine.get_controller_status()
    
    def update_controller_params(self, params: Dict) -> None:
        """
        在线更新控制器参数
        
        参数:
            params: 参数字典，如 {'pid_x_kp': 6000.0}
        """
        self.engine.update_controller_params(params)
    
    def set_mode(self, mode: ControlMode) -> None:
        """
        设置控制模式
        
        参数:
            mode: 控制模式（MANUAL/AUTO）
        """
        self.engine.set_mode(mode)
    
    def get_internal_state(self) -> Dict:
        """
        获取内部状态（用于调试和监控）
        
        返回:
            内部状态字典
        """
        return self.engine.get_internal_state()
    
    def load_path(self, waypoints: List[PathWaypoint]) -> None:
        """
        加载路径点序列
        
        参数:
            waypoints: 路径点列表
        """
        if self.engine.path_tracker is None:
            self.engine.path_tracker = PathTracker(lookahead_distance=2.0)
        self.engine.path_tracker.set_path(waypoints)
    
    def is_path_complete(self) -> bool:
        """判断路径是否完成"""
        if self.engine.path_tracker is not None:
            return self.engine.path_tracker.is_path_complete()
        return False
