"""
控制器引擎
集成状态估计、路径追踪、PID控制和力分配
"""

import numpy as np
import csv
import os
from typing import Dict, Optional
from common.logger import get_logger
from .pid_controller import TripleDOFPIDController
from .force_allocator import WeightedForceAllocator
from .path_tracker import PathTracker
from ..estimation.eskf import ESKF
from ..estimation.angle_filter import AngleFilterArray
from common.dynamics.rope_model import RopeModel
from common.data_structs import (
    SensorData, ControlTarget, ControlOutput, ControllerStatus, ControlMode
)
from common.data_structs import PathWaypoint

log = get_logger(__name__)


class ControlEngine:
    """
    控制器引擎
    
    功能：
    - 状态估计（ESKF）
    - 路径追踪
    - PID控制
    - 力分配
    """
    
    def __init__(self, config: Dict):
        """
        初始化控制器引擎
        
        参数:
            config: 配置字典
        """
        self.config = config
        
        self.eskf = ESKF()
        self.angle_filter = AngleFilterArray('ema')
        self.pid_controller = TripleDOFPIDController()

        from config.vessel_params import vessel_params
        rope_model = RopeModel(vessel_params)
        self.force_allocator = WeightedForceAllocator(
            'quadratic_programming', vessel_params_obj=vessel_params, rope_model=rope_model
        )
        
        self.rope_model = rope_model
        self.current_mode = ControlMode.MANUAL
        self.is_running = False
        
        self.path_tracker = None
        self.current_target = None
        self.last_tensions = None
        self.last_time = 0.0

        self.csv_logger = None
        self._init_csv_logger()
    
    def initialize(self, initial_state: np.ndarray) -> None:
        """
        初始化控制器状态
        
        参数:
            initial_state: 初始状态 [x, y, theta, vx, vy, omega]
        """
        self.eskf.initialize(initial_state)
        self.pid_controller.reset()
        self.angle_filter.reset_all()
        self.last_tensions = None
        self.last_time = 0.0
    
    def reset(self) -> None:
        """重置控制器状态"""
        self.eskf.reset_error_state()
        self.pid_controller.reset()
        self.angle_filter.reset_all()
        self.last_tensions = None
    
    def compute_control(
        self, 
        sensor_data: SensorData, 
        control_target: ControlTarget
    ) -> ControlOutput:
        """
        计算控制输出（核心接口）
        
        参数:
            sensor_data: 传感器原始数据
            control_target: 控制目标
            
        返回:
            ControlOutput: 控制输出对象
        """
        log.debug(f"compute_control: t={sensor_data.timestamp:.3f}")
        
        current_time = sensor_data.timestamp
        dt = current_time - self.last_time if self.last_time > 0 else 0.1
        self.last_time = current_time
        log.debug(f"dt={dt:.3f}s")
        
        log.debug("Stage 1: 状态估计 (ESKF)")
        estimated_state = self._estimate_state(sensor_data, dt)
        log.debug(f"Estimated: pos=({estimated_state[0]:.3f}, {estimated_state[1]:.3f}), "
              f"theta={np.degrees(estimated_state[2]):.2f}deg, "
              f"vel=({estimated_state[3]:.3f}, {estimated_state[4]:.3f}), "
              f"omega={np.degrees(estimated_state[5]):.2f}deg/s")
        
        log.debug("Stage 2: 控制律计算 (PID)")
        target_vx, target_vy, target_omega = 0.0, 0.0, 0.0

        if control_target.mode == ControlMode.AUTO:
            log.debug(f"Control target: mode=AUTO, target_velocity={control_target.target_velocity}")
            #TODO: check this part
            if control_target.target_velocity is not None:
                if self.path_tracker is None:
                    self.path_tracker = PathTracker(lookahead_distance=2.0)
                if control_target.path_waypoints is not None:
                    self.path_tracker.set_path(control_target.path_waypoints)
                tracking = self.path_tracker.compute_target(estimated_state)
                target_x = tracking['target_x']
                target_y = tracking['target_y']
                current_x = estimated_state[0]
                current_y = estimated_state[1]
                current_theta = estimated_state[2]
                dx = target_x - current_x
                dy = target_y - current_y
                dist = np.sqrt(dx**2 + dy**2)
                if dist > 1e-6:
                    target_heading = np.arctan2(dy, dx)
                    target_vx = control_target.target_velocity * np.cos(target_heading)
                    target_vy = control_target.target_velocity * np.sin(target_heading)
                    angle_diff = target_heading - current_theta
                    angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
                    target_omega = angle_diff
        else:
            if control_target.manual_velocity_cmd is not None:
                target_vx = control_target.manual_velocity_cmd[0]
                target_vy = control_target.manual_velocity_cmd[1]
            if control_target.manual_heading_cmd is not None:
                target_omega = control_target.manual_heading_cmd
            log.debug(f"Control target: mode=MANUAL, vx={target_vx:.3f}, vy={target_vy:.3f}, omega={target_omega:.3f}")
        
        control_output, components = self._compute_control_law(
            estimated_state, control_target, current_time
        )
        log.debug(f"Control output: Fx={control_output[0]:.3f}N, Fy={control_output[1]:.3f}N, M={control_output[2]:.3f}Nm")
        pos_err = abs(components['position']['x']['error']) + abs(components['position']['y']['error'])
        heading_err = abs(components['attitude']['error'])
        log.debug(f"Components: pos_err={pos_err:.3f}, heading_err={heading_err:.3f}")
        
        log.debug("Stage 3: 力分配")
        rope_tensions, validation = self._allocate_forces(
            control_output, sensor_data.angles
        )
        log.debug(f"Rope tensions: [{', '.join(f'{t:.1f}' for t in rope_tensions)}] N")
        is_valid = validation['constraints']['min_ok'] and validation['constraints']['max_ok']
        log.debug(f"Validation: valid={is_valid}, force_err={validation['force_error']:.3f}")
        
        log.debug("Stage 4: 电机扭矩计算")
        motor_torques = self._compute_motor_torques(rope_tensions)
        log.debug(f"Motor torques: [{', '.join(f'{t:.1f}' for t in motor_torques)}] Nm")
        
        self.last_tensions = rope_tensions
        
        error_covariance = self.eskf.get_state_covariance()[:6, :6]
        log.debug(f"Stage 5: 构建输出, cov diag=[{', '.join(f'{e:.3f}' for e in error_covariance.diagonal())}]")

        self._log_to_csv(
            timestamp=current_time,
            sensor_data=sensor_data,
            estimated_state=estimated_state,
            target_vx=target_vx,
            target_vy=target_vy,
            target_omega=target_omega,
            control_output=control_output,
            rope_tensions=rope_tensions,
            motor_torques=motor_torques
        )

        return ControlOutput(
            motor_torques=motor_torques,
            estimated_state=estimated_state,
            error_covariance=error_covariance,
            rope_tensions=rope_tensions,
            timestamp=current_time
        )
    
    def _estimate_state(self, sensor_data: SensorData, dt: float) -> np.ndarray:
        """状态估计"""
        imu_measurement = np.array([
            sensor_data.imu_accel_x,
            sensor_data.imu_accel_y,
            sensor_data.imu_omega
        ])
        
        self.eskf.predict(imu_measurement, dt)
        
        gps_measurement = np.array([
            sensor_data.gps_x,
            sensor_data.gps_y,
            sensor_data.gps_theta
        ])
        self.eskf.update_gps(gps_measurement)
        
        return self.eskf.get_state_estimate()
    
    def _compute_control_law(
        self, 
        estimated_state: np.ndarray, 
        control_target: ControlTarget,
        current_time: float
    ) -> tuple:
        """计算控制律"""
        current_x = estimated_state[0]
        current_y = estimated_state[1]
        current_theta = estimated_state[2]
        current_vx = estimated_state[3]
        current_vy = estimated_state[4]
        current_omega = estimated_state[5]

        if control_target.mode == ControlMode.AUTO:
            from .path_tracker import PathTracker
            if self.path_tracker is None:
                self.path_tracker = PathTracker(lookahead_distance=2.0)
            
            if control_target.path_waypoints is not None:
                self.path_tracker.set_path(control_target.path_waypoints)
            
            target_vx = 0.0
            target_vy = 0.0
            target_omega = 0.0
            
            if control_target.target_velocity is not None:
                tracking = self.path_tracker.compute_target(estimated_state)
                target_x = tracking['target_x']
                target_y = tracking['target_y']
                
                dx = target_x - current_x
                dy = target_y - current_y
                dist = np.sqrt(dx**2 + dy**2)
                
                if dist > 1e-6:
                    target_heading = np.arctan2(dy, dx)
                    target_vx = control_target.target_velocity * np.cos(target_heading)
                    target_vy = control_target.target_velocity * np.sin(target_heading)
                    
                    angle_diff = target_heading - current_theta
                    # 将角度差规范化到 -π, π 范围，即取最短旋转路径
                    angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
                    target_omega = angle_diff
            else:
                target_vx = 0.0
                target_vy = 0.0
                target_omega = 0.0
        else:
            if control_target.manual_velocity_cmd is not None:
                target_vx = control_target.manual_velocity_cmd[0]
                target_vy = control_target.manual_velocity_cmd[1]
            else:
                target_vx = 0.0
                target_vy = 0.0

            if control_target.manual_heading_cmd is not None:
                target_omega = control_target.manual_heading_cmd
            else:
                target_omega = 0.0

        target_velocity = np.array([target_vx, target_vy, target_omega])
        current_velocity = np.array([current_vx, current_vy, current_omega])
        
        return self.pid_controller.update(
            estimated_state, target_velocity, current_time, current_velocity
        )
    
    def _allocate_forces(
        self, 
        control_output: np.ndarray,
        rope_angles: np.ndarray
    ) -> tuple:
        """力分配"""
        desired_force = control_output[:2]
        desired_moment = control_output[2]

        rope_tensions, validation = self.force_allocator.allocate(
            desired_force, desired_moment, self.last_tensions,
            rope_angles=rope_angles, direction_source='sensor_angle'
        )
        
        return rope_tensions, validation
    
    def _compute_motor_torques(self, rope_tensions: np.ndarray) -> np.ndarray:
        """计算电机扭矩"""
        from config.vessel_params import vessel_params

        rope_radius = vessel_params.winch_drum_radius
        motor_torques = rope_radius * rope_tensions
        motor_torques = np.clip(motor_torques, vessel_params.motor_torque_min, vessel_params.motor_torque_max)

        return motor_torques
    
    def get_controller_status(self) -> ControllerStatus:
        """获取控制器状态"""
        estimated_state = self.eskf.get_state_estimate()
        
        position_error = np.linalg.norm(estimated_state[:2])
        heading_error = abs(estimated_state[2])
        control_output_magnitude = 0.0
        
        return ControllerStatus(
            is_running=self.is_running,
            current_mode=self.current_mode,
            position_error=position_error,
            heading_error=heading_error,
            control_output_magnitude=control_output_magnitude
        )
    
    def update_controller_params(self, params: Dict) -> None:
        """在线更新控制器参数"""
        if 'pid_x_kp' in params:
            new_params = {'kp': params['pid_x_kp']}
            self.pid_controller.position_controller.pid_x.adjust_gains(new_params)
            self.pid_controller.position_controller.pid_y.adjust_gains(new_params)
    
    def set_mode(self, mode: ControlMode) -> None:
        """设置控制模式"""
        if mode != self.current_mode:
            self.current_mode = mode
            self.reset()
    
    def get_internal_state(self) -> Dict:
        """获取内部状态"""
        return {
            'estimated_state': self.eskf.get_state_estimate(),
            'error_state': self.eskf.get_error_state(),
            'gyro_bias': self.eskf.get_gyro_bias(),
            'current_mode': self.current_mode.value,
            'is_running': self.is_running
        }

    def load_path(self, waypoints: list) -> None:
        """加载路径点序列"""
        if self.path_tracker is None:
            self.path_tracker = PathTracker(lookahead_distance=2.0)
        self.path_tracker.set_path(waypoints)

    def is_path_complete(self) -> bool:
        """判断路径是否完成"""
        if self.path_tracker is not None:
            return self.path_tracker.is_path_complete()
        return False

    def _init_csv_logger(self) -> None:
        """初始化CSV日志记录器"""
        csv_path = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(__file__))), 'data', 'control_log.csv')
        os.makedirs(os.path.dirname(csv_path), exist_ok=True)

        fieldnames = [
            'timestamp',
            'gps_x', 'gps_y', 'gps_theta',
            'imu_accel_x', 'imu_accel_y', 'imu_omega',
            'est_x', 'est_y', 'est_theta', 'est_vx', 'est_vy', 'est_omega',
            'target_vx', 'target_vy', 'target_omega',
            'angle_0', 'angle_1', 'angle_2', 'angle_3', 'angle_4', 'angle_5', 'angle_6', 'angle_7',
            'Fx', 'Fy', 'M',
            'tension_0', 'tension_1', 'tension_2', 'tension_3',
            'torque_0', 'torque_1', 'torque_2', 'torque_3'
        ]

        self.csv_logger = open(csv_path, 'w', newline='')
        self.csv_writer = csv.DictWriter(self.csv_logger, fieldnames=fieldnames)
        self.csv_writer.writeheader()
        self.csv_logger.flush()

    def _log_to_csv(
        self,
        timestamp: float,
        sensor_data: SensorData,
        estimated_state: np.ndarray,
        target_vx: float,
        target_vy: float,
        target_omega: float,
        control_output: np.ndarray,
        rope_tensions: np.ndarray,
        motor_torques: np.ndarray
    ) -> None:
        """记录控制数据到CSV"""
        row = {
            'timestamp': timestamp,
            'gps_x': sensor_data.gps_x,
            'gps_y': sensor_data.gps_y,
            'gps_theta': sensor_data.gps_theta,
            'imu_accel_x': sensor_data.imu_accel_x,
            'imu_accel_y': sensor_data.imu_accel_y,
            'imu_omega': sensor_data.imu_omega,
            'est_x': estimated_state[0],
            'est_y': estimated_state[1],
            'est_theta': estimated_state[2],
            'est_vx': estimated_state[3],
            'est_vy': estimated_state[4],
            'est_omega': estimated_state[5],
            'target_vx': target_vx,
            'target_vy': target_vy,
            'target_omega': target_omega,
            'angle_0': sensor_data.angles[0] if len(sensor_data.angles) > 0 else 0.0,
            'angle_1': sensor_data.angles[1] if len(sensor_data.angles) > 1 else 0.0,
            'angle_2': sensor_data.angles[2] if len(sensor_data.angles) > 2 else 0.0,
            'angle_3': sensor_data.angles[3] if len(sensor_data.angles) > 3 else 0.0,
            'angle_4': sensor_data.angles[4] if len(sensor_data.angles) > 4 else 0.0,
            'angle_5': sensor_data.angles[5] if len(sensor_data.angles) > 5 else 0.0,
            'angle_6': sensor_data.angles[6] if len(sensor_data.angles) > 6 else 0.0,
            'angle_7': sensor_data.angles[7] if len(sensor_data.angles) > 7 else 0.0,
            'Fx': control_output[0],
            'Fy': control_output[1],
            'M': control_output[2],
            'tension_0': rope_tensions[0] if len(rope_tensions) > 0 else 0.0,
            'tension_1': rope_tensions[1] if len(rope_tensions) > 1 else 0.0,
            'tension_2': rope_tensions[2] if len(rope_tensions) > 2 else 0.0,
            'tension_3': rope_tensions[3] if len(rope_tensions) > 3 else 0.0,
            'torque_0': motor_torques[0] if len(motor_torques) > 0 else 0.0,
            'torque_1': motor_torques[1] if len(motor_torques) > 1 else 0.0,
            'torque_2': motor_torques[2] if len(motor_torques) > 2 else 0.0,
            'torque_3': motor_torques[3] if len(motor_torques) > 3 else 0.0,
        }
        self.csv_writer.writerow(row)
        self.csv_logger.flush()
