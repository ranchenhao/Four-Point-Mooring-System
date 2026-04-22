"""
控制模块基础测试
"""

import numpy as np
import sys
sys.path.insert(0, '..')

from control.interface.control_api import ControlAPI
from control.utils.data_structs import (
    ControlMode, SensorData, PathWaypoint, ControlTarget
)


def test_control_api():
    """测试控制API"""
    print("测试控制API...")
    
    # 初始化控制API
    config = {}
    control_api = ControlAPI(config)
    
    # 初始化控制器状态
    initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    control_api.initialize(initial_state)
    
    # 创建传感器数据
    sensor_data = SensorData(
        gps_x=0.0,
        gps_y=0.0,
        gps_theta=0.0,
        imu_accel_x=0.0,
        imu_accel_y=0.0,
        imu_omega=0.0,
        angles=np.zeros(8),
        rope_lengths=np.array([100.0, 100.0, 100.0, 100.0]),
        timestamp=0.0
    )
    
    # 创建控制目标 (自动模式)
    waypoints = [
        PathWaypoint(x=10.0, y=0.0, theta=0.0),
        PathWaypoint(x=10.0, y=10.0, theta=1.57)
    ]
    control_target = ControlTarget(
        mode=ControlMode.AUTO,
        path_waypoints=waypoints,
        target_velocity=0.5
    )
    
    # 计算控制输出
    control_output = control_api.compute_control(sensor_data, control_target)
    
    print(f"控制输出: {control_output.motor_torques}")
    print(f"估计状态: {control_output.estimated_state}")
    
    # 获取控制器状态
    status = control_api.get_controller_status()
    print(f"控制器状态: {status}")
    
    print("控制API测试完成!")
    return True


def test_path_tracker():
    """测试路径追踪器"""
    print("\n测试路径追踪器...")
    
    from control.core.path_tracker import PathTracker
    
    # 初始化路径追踪器
    tracker = PathTracker(lookahead_distance=2.0)
    
    # 设置路径
    waypoints = [
        PathWaypoint(x=0.0, y=0.0, theta=0.0),
        PathWaypoint(x=10.0, y=0.0, theta=0.0),
        PathWaypoint(x=10.0, y=10.0, theta=1.57),
        PathWaypoint(x=0.0, y=10.0, theta=3.14)
    ]
    tracker.set_path(waypoints)
    
    # 测试当前位置
    current_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    target = tracker.compute_target(current_state, target_velocity=0.5)
    
    print(f"目标位置: ({target.target_x}, {target.target_y})")
    print(f"目标朝向: {target.target_theta}")
    print(f"到路径距离: {target.distance_to_path}")
    
    print("路径追踪器测试完成!")
    return True


if __name__ == "__main__":
    try:
        test_control_api()
        test_path_tracker()
        print("\n所有测试通过!")
    except Exception as e:
        print(f"\n测试失败: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
