"""
环境模块 - 轨迹生成器
生成船体目标轨迹，包括正方形轨迹和圆弧平滑过渡
"""

import numpy as np
from typing import Tuple, List
from config.params import simulation_params

class TrajectoryGenerator:
    """轨迹生成器类"""
    
    def __init__(self):
        """初始化轨迹生成器"""
        self.size = simulation_params.trajectory_size  # 正方形边长
        self.speed = simulation_params.trajectory_speed  # 恒定速度
        self.turning_radius = simulation_params.turning_radius  # 转弯半径
        self.turning_time_ratio = simulation_params.turning_time_ratio  # 转弯时间比例
        self.dt = simulation_params.dt
        
        # 计算轨迹参数
        self.straight_time = self.size / self.speed  # 直线段时间
        self.turning_time = self.straight_time * self.turning_time_ratio  # 转弯段时间
        self.total_segment_time = self.straight_time + self.turning_time  # 单边总时间
        self.total_trajectory_time = 4 * self.total_segment_time  # 整个轨迹时间
        
        # 转弯角速度（恒定）
        self.turning_omega = self.speed / self.turning_radius
        
        print(f"轨迹参数:")
        print(f"  正方形边长: {self.size}m")
        print(f"  恒定速度: {self.speed}m/s")
        print(f"  转弯半径: {self.turning_radius}m")
        print(f"  直线段时间: {self.straight_time:.1f}s")
        print(f"  转弯段时间: {self.turning_time:.1f}s")
        print(f"  单边总时间: {self.total_segment_time:.1f}s")
        print(f"  整个轨迹时间: {self.total_trajectory_time:.1f}s")
    
    def get_trajectory_point(self, t: float) -> Tuple[float, float, float]:
        """
        获取指定时间的目标轨迹点
        
        参数:
            t: 时间 [s]
            
        返回:
            x, y, theta: 目标位置和姿态
        """
        # 确保时间在有效范围内
        t = t % self.total_trajectory_time
        
        # 计算当前是第几条边（0-3）
        segment_index = int(t / self.total_segment_time)
        segment_time = t % self.total_segment_time
        
        # 根据边的索引计算基础方向
        base_theta = segment_index * np.pi / 2  # 0°, 90°, 180°, 270°
        
        if segment_time <= self.straight_time:
            # 直线段（圆角矩形的直边）
            progress = segment_time / self.straight_time
            
            if segment_index == 0:  # 第一条边（右）：从(R,0)到(size-R,0)
                x = self.turning_radius + progress * (self.size - 2 * self.turning_radius)
                y = 0.0
                theta = 0.0
            elif segment_index == 1:  # 第二条边（上）：从(size,R)到(size,size-R)
                x = self.size
                y = self.turning_radius + progress * (self.size - 2 * self.turning_radius)
                theta = np.pi / 2
            elif segment_index == 2:  # 第三条边（左）：从(size-R,size)到(R,size)
                x = self.size - self.turning_radius - progress * (self.size - 2 * self.turning_radius)
                y = self.size
                theta = np.pi
            else:  # 第四条边（下）：从(0,size-R)到(0,R)
                x = 0.0
                y = self.size - self.turning_radius - progress * (self.size - 2 * self.turning_radius)
                theta = 3 * np.pi / 2
                
        else:
            # 转弯段
            turning_progress = (segment_time - self.straight_time) / self.turning_time
            
            if segment_index == 0:  # 从边1转到边2
                # 圆角矩形：从(size-R, 0)到(size, R)，中心(size-R, R)
                center_x = self.size - self.turning_radius
                center_y = self.turning_radius
                start_angle = -np.pi / 2
                
                angle = start_angle + turning_progress * np.pi / 2
                x = center_x + self.turning_radius * np.cos(angle)
                y = center_y + self.turning_radius * np.sin(angle)
                theta = np.pi/2 + turning_progress * np.pi / 2
                
            elif segment_index == 1:  # 从边2转到边3
                # 从(size, size-R)到(size-R, size)，中心(size-R, size-R)
                center_x = self.size - self.turning_radius
                center_y = self.size - self.turning_radius
                start_angle = 0
                
                angle = start_angle + turning_progress * np.pi / 2
                x = center_x + self.turning_radius * np.cos(angle)
                y = center_y + self.turning_radius * np.sin(angle)
                theta = np.pi/2 + turning_progress * np.pi / 2
                
            elif segment_index == 2:  # 从边3转到边4
                # 从(R, size)到(0, size-R)，中心(R, size-R)
                center_x = self.turning_radius
                center_y = self.size - self.turning_radius
                start_angle = np.pi / 2
                
                angle = start_angle + turning_progress * np.pi / 2
                x = center_x + self.turning_radius * np.cos(angle)
                y = center_y + self.turning_radius * np.sin(angle)
                theta = np.pi + turning_progress * np.pi / 2
                
            else:  # 从边4转到边1
                # 从(0, R)到(R, 0)，中心(R, R)
                center_x = self.turning_radius
                center_y = self.turning_radius
                start_angle = np.pi
                
                angle = start_angle + turning_progress * np.pi / 2
                x = center_x + self.turning_radius * np.cos(angle)
                y = center_y + self.turning_radius * np.sin(angle)
                theta = 3*np.pi/2 + turning_progress * np.pi / 2
        
        return x, y, theta
    
    def get_trajectory_array(self, times: np.ndarray) -> np.ndarray:
        """
        批量生成轨迹点
        
        参数:
            times: 时间数组 [s]
            
        返回:
            轨迹数组，形状为 (N, 3)，每行是 [x, y, theta]
        """
        trajectory = np.zeros((len(times), 3))
        for i, t in enumerate(times):
            trajectory[i] = self.get_trajectory_point(t)
        
        return trajectory
    
    def get_velocity(self, t: float) -> Tuple[float, float, float]:
        """
        获取指定时间的目标速度
        
        参数:
            t: 时间 [s]
            
        返回:
            vx, vy, omega: 目标线速度和角速度
        """
        t = t % self.total_trajectory_time
        segment_index = int(t / self.total_segment_time)
        segment_time = t % self.total_segment_time
        
        if segment_time <= self.straight_time:
            # 直线段
            if segment_index == 0:  # 右
                vx, vy, omega = self.speed, 0.0, 0.0
            elif segment_index == 1:  # 上
                vx, vy, omega = 0.0, self.speed, 0.0
            elif segment_index == 2:  # 左
                vx, vy, omega = -self.speed, 0.0, 0.0
            else:  # 下
                vx, vy, omega = 0.0, -self.speed, 0.0
        else:
            # 转弯段
            if segment_index == 0:  # 从右转到上
                vx, vy, omega = 0.0, self.speed, self.turning_omega
            elif segment_index == 1:  # 从上转到左
                vx, vy, omega = -self.speed, 0.0, self.turning_omega
            elif segment_index == 2:  # 从左转到下
                vx, vy, omega = 0.0, -self.speed, self.turning_omega
            else:  # 从下转到右
                vx, vy, omega = self.speed, 0.0, self.turning_omega
        
        return vx, vy, omega
    
    def get_acceleration(self, t: float) -> Tuple[float, float, float]:
        """
        获取指定时间的目标加速度
        
        参数:
            t: 时间 [s]
            
        返回:
            ax, ay, alpha: 目标线加速度和角加速度
        """
        t = t % self.total_trajectory_time
        segment_index = int(t / self.total_segment_time)
        segment_time = t % self.total_segment_time
        
        # 默认为零加速度
        ax, ay, alpha = 0.0, 0.0, 0.0
        
        # 在直线段和转弯段的交界处有加速度变化
        if abs(segment_time - self.straight_time) < self.dt:
            if segment_index == 0:  # 从直线转到转弯
                ax, ay, alpha = 0.0, self.speed * self.turning_omega, 0.0
            elif segment_index == 1:  # 从转弯转到直线
                ax, ay, alpha = -self.speed * self.turning_omega, 0.0, 0.0
            elif segment_index == 2:  # 从直线转到转弯
                ax, ay, alpha = 0.0, -self.speed * self.turning_omega, 0.0
            elif segment_index == 3:  # 从转弯转到直线
                ax, ay, alpha = self.speed * self.turning_omega, 0.0, 0.0
        
        return ax, ay, alpha
    
    def is_turning(self, t: float) -> bool:
        """
        判断指定时间是否处于转弯段
        
        参数:
            t: 时间 [s]
            
        返回:
            是否在转弯段
        """
        t = t % self.total_trajectory_time
        segment_index = int(t / self.total_segment_time)
        segment_time = t % self.total_segment_time
        
        return segment_time > self.straight_time
    
    def get_nearest_point(self, current_x: float, current_y: float, 
                          look_ahead: float = 2.0) -> Tuple[float, float, float]:
        """
        获取距离当前位置最近的轨迹点（带前看机制）
        
        参数:
            current_x: 当前X坐标
            current_y: 当前Y坐标
            look_ahead: 前看距离 [m]，沿轨迹前进寻找目标点
            
        返回:
            x, y, theta: 最近轨迹点的位置和姿态
        """
        num_samples = 1000
        times = np.linspace(0, self.total_trajectory_time, num_samples)
        trajectory = self.get_trajectory_array(times)
        
        distances = np.sqrt((trajectory[:, 0] - current_x)**2 + 
                          (trajectory[:, 1] - current_y)**2)
        
        base_idx = np.argmin(distances)
        
        if look_ahead > 0 and base_idx < len(times) - 1:
            for i in range(base_idx + 1, len(times)):
                if distances[i] >= look_ahead:
                    return trajectory[i, 0], trajectory[i, 1], trajectory[i, 2]
        
        return trajectory[base_idx, 0], trajectory[base_idx, 1], trajectory[base_idx, 2]
    
    def get_nearest_point_with_time(self, current_x: float, current_y: float,
                                    current_time: float) -> Tuple[float, float, float, float]:
        """
        获取距离当前位置最近的轨迹点，并返回对应时间
        
        参数:
            current_x: 当前X坐标
            current_y: 当前Y坐标
            current_time: 当前时间
            
        返回:
            x, y, theta, t: 最近轨迹点的位置、姿态和时间
        """
        num_samples = 1000
        times = np.linspace(0, self.total_trajectory_time, num_samples)
        trajectory = self.get_trajectory_array(times)
        
        distances = np.sqrt((trajectory[:, 0] - current_x)**2 + 
                          (trajectory[:, 1] - current_y)**2)
        
        min_idx = np.argmin(distances)
        
        return (trajectory[min_idx, 0], trajectory[min_idx, 1], 
                trajectory[min_idx, 2], times[min_idx])

def test_trajectory():
    """测试轨迹生成器"""
    print("=== 轨迹生成器测试 ===")
    
    # 创建轨迹生成器
    traj_gen = TrajectoryGenerator()
    
    # 测试几个关键点
    test_times = [0, 10, 40, 50, 80, 120, 160, 170, 200]
    
    print("\n关键轨迹点:")
    print("时间(s)\tx(m)\ty(m)\ttheta(deg)")
    print("-" * 40)
    
    for t in test_times:
        x, y, theta = traj_gen.get_trajectory_point(t)
        print(f"{t:6.1f}\t{x:6.1f}\t{y:6.1f}\t{np.rad2deg(theta):6.1f}")
    
    # 生成完整轨迹
    times = np.linspace(0, traj_gen.total_trajectory_time, 200)
    trajectory = traj_gen.get_trajectory_array(times)
    
    print(f"\n轨迹统计:")
    print(f"X范围: {trajectory[:, 0].min():.1f} 到 {trajectory[:, 0].max():.1f}")
    print(f"Y范围: {trajectory[:, 1].min():.1f} 到 {trajectory[:, 1].max():.1f}")
    print(f"总长度: {np.sum(np.sqrt(np.diff(trajectory[:, 0])**2 + np.diff(trajectory[:, 1])**2)):.1f}m")

if __name__ == "__main__":
    test_trajectory()