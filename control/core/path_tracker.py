"""
路径追踪算法
根据当前位置和路径点序列，计算期望速度和朝向
"""

import numpy as np
from typing import List, Tuple
from ..utils.data_structs import PathWaypoint, PathTrackingOutput


class PathTracker:
    """路径追踪算法"""
    
    def __init__(self, lookahead_distance: float = 2.0):
        """
        初始化路径追踪器
        
        参数:
            lookahead_distance: 前看距离 [m]
        """
        self.lookahead_distance = lookahead_distance
        self.waypoints: List[PathWaypoint] = []
        self.current_index: int = 0
        self.is_complete: bool = False
        self.current_lookahead_index: int = 0
    
    def set_path(self, waypoints: List[PathWaypoint]) -> None:
        """
        设置路径点序列
        
        参数:
            waypoints: 路径点列表
        """
        self.waypoints = waypoints
        self.current_index = 0
        self.is_complete = False
        self.current_lookahead_index = 0
    
    def reset(self) -> None:
        """重置追踪状态"""
        self.current_index = 0
        self.is_complete = False
        self.current_lookahead_index = 0
    
    def compute_target(
        self, 
        current_state: np.ndarray, 
        target_velocity: float
    ) -> PathTrackingOutput:
        """
        计算当前目标
        
        参数:
            current_state: 当前状态 [x, y, theta, vx, vy, omega]
            target_velocity: 目标平移速度 [m/s]
            
        返回:
            PathTrackingOutput: 追踪输出
        """
        if len(self.waypoints) == 0:
            return PathTrackingOutput(
                target_x=0.0,
                target_y=0.0,
                target_theta=0.0,
                target_vx=0.0,
                target_vy=0.0,
                target_omega=0.0,
                lookahead_index=0,
                distance_to_path=0.0
            )
        
        current_x, current_y = current_state[0], current_state[1]
        current_theta = current_state[2]
        
        self.current_index = self._find_closest_waypoint(current_x, current_y)
        self.current_lookahead_index = self._find_lookahead_point(
            current_x, current_y, self.current_index
        )
        
        if self.current_lookahead_index >= len(self.waypoints) - 1:
            self.is_complete = True
            self.current_lookahead_index = len(self.waypoints) - 1
        
        target_wp = self.waypoints[self.current_lookahead_index]
        
        target_theta = self._compute_target_heading(
            current_x, current_y, 
            target_wp.x, target_wp.y,
            current_theta
        )
        
        distance_to_path = self._compute_distance_to_path(current_x, current_y)
        
        return PathTrackingOutput(
            target_x=target_wp.x,
            target_y=target_wp.y,
            target_theta=target_theta,
            target_vx=target_velocity * np.cos(target_theta),
            target_vy=target_velocity * np.sin(target_theta),
            target_omega=0.0,
            lookahead_index=self.current_lookahead_index,
            distance_to_path=distance_to_path
        )
    
    def is_path_complete(self) -> bool:
        """判断路径是否完成"""
        return self.is_complete
    
    def _find_closest_waypoint(self, x: float, y: float) -> int:
        """找到最近的路径点"""
        min_dist = float('inf')
        closest_idx = self.current_index
        
        start_idx = max(0, self.current_index - 10)
        end_idx = min(len(self.waypoints), self.current_index + 20)
        
        for i in range(start_idx, end_idx):
            wp = self.waypoints[i]
            dist = np.sqrt((x - wp.x)**2 + (y - wp.y)**2)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        return closest_idx
    
    def _find_lookahead_point(self, x: float, y: float, start_idx: int) -> int:
        """找到前看点"""
        accumulated_dist = 0.0
        
        for i in range(start_idx, len(self.waypoints)):
            wp = self.waypoints[i]
            dist = np.sqrt((x - wp.x)**2 + (y - wp.y)**2)
            accumulated_dist = max(accumulated_dist, dist)
            
            if accumulated_dist >= self.lookahead_distance:
                return i
        
        return len(self.waypoints) - 1
    
    def _compute_target_heading(
        self, current_x: float, current_y: float,
        target_x: float, target_y: float,
        current_theta: float
    ) -> float:
        """计算目标朝向"""
        dx = target_x - current_x
        dy = target_y - current_y
        dist = np.sqrt(dx**2 + dy**2)
        
        if dist < 1e-6:
            return current_theta
        
        target_theta = np.arctan2(dy, dx)
        
        angle_diff = target_theta - current_theta
        angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
        
        return target_theta
    
    def _compute_distance_to_path(self, x: float, y: float) -> float:
        """计算到路径的垂直距离"""
        if len(self.waypoints) < 2:
            return 0.0
        
        min_dist = float('inf')
        
        for i in range(self.current_index, min(len(self.waypoints) - 1, self.current_index + 10)):
            wp1 = self.waypoints[i]
            wp2 = self.waypoints[i + 1]
            dist = self._point_to_segment_distance(x, y, wp1.x, wp1.y, wp2.x, wp2.y)
            min_dist = min(min_dist, dist)
        
        return min_dist
    
    def _point_to_segment_distance(
        self, px: float, py: float,
        x1: float, y1: float, x2: float, y2: float
    ) -> float:
        """计算点到线段的距离"""
        dx = x2 - x1
        dy = y2 - y1
        length_sq = dx**2 + dy**2
        
        if length_sq < 1e-6:
            return np.sqrt((px - x1)**2 + (py - y1)**2)
        
        t = max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / length_sq))
        projection_x = x1 + t * dx
        projection_y = y1 + t * dy
        
        return np.sqrt((px - projection_x)**2 + (py - projection_y)**2)
