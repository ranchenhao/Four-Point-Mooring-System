"""
控制模块基础测试
"""

import numpy as np
import sys
sys.path.insert(0, '..')

from control.core.control_engine import ControlEngine
from common.utils.data_structs import (
    ControlMode, SensorData, PathWaypoint, ControlTarget
)
from common.utils.system_logger import get_logger

log = get_logger(__name__)


def test_control_engine():
    """测试控制API"""
    log.info("测试控制API...")
    
    config = {}
    control_engine = ControlEngine(config)
    
    initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    control_engine.initialize(initial_state)
    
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
    
    waypoints = [
        PathWaypoint(x=10.0, y=0.0, theta=0.0),
        PathWaypoint(x=10.0, y=10.0, theta=1.57)
    ]
    control_target = ControlTarget(
        mode=ControlMode.AUTO,
        path_waypoints=waypoints,
        target_velocity=0.5
    )
    
    control_output = control_engine.compute_control(sensor_data, control_target)
    
    log.debug(f"控制输出: {control_output.motor_torques}")
    log.debug(f"估计状态: {control_output.estimated_state}")
    
    status = control_engine.get_controller_status()
    log.debug(f"控制器状态: {status}")
    
    log.success("控制API测试完成!")
    return True


def test_path_tracker():
    """测试路径追踪器"""
    log.info("测试路径追踪器...")
    
    from control.core.path_tracker import PathTracker
    
    tracker = PathTracker(lookahead_distance=2.0)
    
    waypoints = [
        PathWaypoint(x=0.0, y=0.0, theta=0.0),
        PathWaypoint(x=10.0, y=0.0, theta=0.0),
        PathWaypoint(x=10.0, y=10.0, theta=1.57),
        PathWaypoint(x=0.0, y=10.0, theta=3.14)
    ]
    tracker.set_path(waypoints)
    
    current_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    target = tracker.compute_target(current_state, target_velocity=0.5)
    
    log.debug(f"目标位置: ({target.target_x}, {target.target_y})")
    log.debug(f"目标朝向: {target.target_theta}")
    log.debug(f"到路径距离: {target.distance_to_path}")
    
    log.success("路径追踪器测试完成!")
    return True


if __name__ == "__main__":
    try:
        test_control_engine()
        test_path_tracker()
        log.success("所有测试通过!")
    except Exception as e:
        log.fatal(f"测试失败: {e}")
        import traceback
        log.error(traceback.format_exc())
        sys.exit(1)
