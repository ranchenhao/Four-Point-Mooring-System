"""
交互服务器主网关
"""

from enum import Enum
from typing import Dict, List, Optional
from dataclasses import dataclass
import threading
import time
import numpy as np

from .communication.protocol import CommandType, MessageType, SystemState, VesselState, MotorState
from .communication.websocket_server import WebSocketServerRunner
from common.logger import get_logger
from common.data_structs import ControlTarget, ControlMode, SensorData, PathWaypoint
from config import vessel_params
from config import controller_params

log = get_logger(__name__)


class InteractionGateway:
    """
    交互服务器主网关
    
    职责：
    - 指令路由与调度
    - 参数管理
    - 安全逻辑
    - 与控制模块和Modbus客户端交互
    """
    
    def __init__(self, config: Dict):
        """
        初始化网关
        
        参数:
            config: 网关配置
        """
        self.config = config
        self._gateway_active = False
        self.is_running = False
        self.control_engine = None
        self.modbus_client = None
        self.websocket_server = None
        self.ws_runner = None
        self.database = None
        
        self.current_mode = "MANUAL"
        self.current_target = None
        self.target_waypoints = []
        self.control_thread = None
        self.state_pusher_thread = None

        self._target_velocity = 0.5
        self._current_control_target = None
        self._init_default_control_target()

        log.success("交互网关初始化完成")

    def _init_default_control_target(self):
        """初始化默认控制目标"""
        self._current_control_target = ControlTarget(
            mode=ControlMode.MANUAL,
            manual_velocity_cmd=None,
            manual_heading_cmd=0.0,
            path_waypoints=None,
            target_velocity=self._target_velocity
        )
    
    def start(self) -> None:
        """启动网关"""
        if self.control_engine is None:
            raise RuntimeError("control_engine 必须在启动前初始化")
        
        self._gateway_active = True
        self.is_running = False  # 默认停止，需要客户端显式启动
        
        # 启动控制循环线程
        self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()
        
        # 启动状态推送线程
        self.state_pusher_thread = threading.Thread(target=self._state_pusher_loop, daemon=True)
        self.state_pusher_thread.start()
        
        log.success("交互网关已启动")
    
    def stop(self) -> None:
        """停止网关"""
        self._gateway_active = False
        self.is_running = False
        
        if self.control_thread:
            self.control_thread.join(timeout=2.0)
        
        if self.state_pusher_thread:
            self.state_pusher_thread.join(timeout=2.0)
        
        log.info("交互网关已停止")
    
    def handle_client_command(self, command: Dict) -> Optional[Dict]:
        """
        处理客户端指令
        
        参数:
            command: 客户端指令
            
        返回:
            响应消息（可选）
        """
        command_type = command.get('command')
        payload = command.get('payload', {})
        
        if command_type == CommandType.START.value:
            return self._handle_start(payload)
        elif command_type == CommandType.STOP.value:
            return self._handle_stop(payload)
        elif command_type == CommandType.SET_MODE.value:
            return self._handle_set_mode(payload)
        elif command_type == CommandType.SET_TARGET_VELOCITY.value:
            return self._handle_set_target_velocity(payload)
        elif command_type == CommandType.LOAD_PATH.value:
            return self._handle_load_path(payload)
        elif command_type == CommandType.MANUAL_CONTROL.value:
            return self._handle_manual_control(payload)
        elif command_type == CommandType.UPDATE_PARAMS.value:
            return self._handle_update_params(payload)
        elif command_type == CommandType.GET_PARAMS.value:
            return self._handle_get_params(payload)
        elif command_type == CommandType.GET_STATUS.value:
            return self._handle_get_status(payload)
        else:
            return {'error': f'Unknown command: {command_type}'}
    
    def _handle_start(self, payload: Dict) -> Dict:
        """处理启动指令"""
        self.is_running = True
        return {'status': 'success', 'message': 'System started'}
    
    def _handle_stop(self, payload: Dict) -> Dict:
        """处理停止指令"""
        self.is_running = False
        # TODO: 停止后应锁紧
        self._write_zero_torques()
        return {'status': 'success', 'message': 'System stopped'}

    def _write_zero_torques(self):
        """写入零扭矩（安全停止）"""
        zero_torques = np.zeros(4)
        if self.modbus_client and self.modbus_client.is_connected:
            self.modbus_client.write_motor_torques(zero_torques)
        self.current_motor_torques = zero_torques
    
    def _handle_set_mode(self, payload: Dict) -> Dict:
        """处理模式切换指令"""
        mode = payload.get('mode', 'MANUAL')
        self.current_mode = mode
        control_mode = ControlMode.MANUAL if mode == 'MANUAL' else ControlMode.AUTO
        self.control_engine.set_mode(control_mode)
        return {'status': 'success', 'mode': mode}
    
    def _handle_set_target_velocity(self, payload: Dict) -> Dict:
        """处理目标速度设置"""
        velocity = payload.get('velocity', 0.5)
        self._target_velocity = velocity
        self._current_control_target = ControlTarget(
            mode=self._current_control_target.mode,
            manual_velocity_cmd=self._current_control_target.manual_velocity_cmd,
            manual_heading_cmd=self._current_control_target.manual_heading_cmd,
            path_waypoints=self._current_control_target.path_waypoints,
            target_velocity=velocity
        )
        return {'status': 'success', 'velocity': velocity}
    
    def _handle_load_path(self, payload: Dict) -> Dict:
        """处理路径加载"""
        waypoints = payload.get('waypoints', [])
        self.target_waypoints = waypoints
        log.info(f"收到路径: {len(waypoints)} 个路径点")
        wp_objects = [PathWaypoint(**wp) for wp in waypoints]

        self._current_control_target = ControlTarget(
            mode=ControlMode.AUTO,
            path_waypoints=wp_objects,
            target_velocity=self._target_velocity,
            manual_velocity_cmd=None,
            manual_heading_cmd=None
        )

        self.control_engine.load_path(wp_objects)
        return {'status': 'success', 'waypoints_count': len(waypoints)}
    
    def _handle_manual_control(self, payload: Dict) -> Dict:
        """处理手动控制"""
        velocity_cmd = payload.get('velocity_cmd')
        heading_cmd = payload.get('heading_cmd')

        velocity_array = None
        if velocity_cmd is not None:
            vx = velocity_cmd.get('x', 0.0) if isinstance(velocity_cmd, dict) else 0.0
            vy = velocity_cmd.get('y', 0.0) if isinstance(velocity_cmd, dict) else 0.0
            velocity_array = np.array([float(vx), float(vy)])

        heading_value = 0.0
        if heading_cmd is not None:
            heading_value = float(heading_cmd)

        self._current_control_target = ControlTarget(
            mode=ControlMode.MANUAL,
            manual_velocity_cmd=velocity_array,
            manual_heading_cmd=heading_value,
            path_waypoints=None,
            target_velocity=self._target_velocity
        )

        return {'status': 'success'}
    
    def _handle_update_params(self, payload: Dict) -> Dict:
        """处理参数更新"""
        self.control_engine.update_controller_params(payload)
        return {'status': 'success'}
    
    def _handle_get_params(self, payload: Dict) -> Dict:
        """处理参数范围查询"""
        return {
            'status': 'success',
            'data': {
                'velocity': {
                    'max_velocity': vessel_params.max_velocity,
                    'max_angular_velocity': vessel_params.max_angular_velocity,
                    'min_velocity': 0.0
                },
                'motor': {
                    'max_torque': {'min': 0, 'max': controller_params.motor_max_torque},
                    'max_speed': {'min': 0, 'max': controller_params.motor_max_speed}
                },
                'pid': {
                    'x': {
                        'kp': {'min': 0, 'max': controller_params.pid_x['output_limit']},
                        'ki': {'min': 0, 'max': controller_params.pid_x['output_limit']},
                        'kd': {'min': 0, 'max': controller_params.pid_x['output_limit']}
                    },
                    'y': {
                        'kp': {'min': 0, 'max': controller_params.pid_y['output_limit']},
                        'ki': {'min': 0, 'max': controller_params.pid_y['output_limit']},
                        'kd': {'min': 0, 'max': controller_params.pid_y['output_limit']}
                    },
                    'theta': {
                        'kp': {'min': 0, 'max': controller_params.pid_theta['output_limit']},
                        'ki': {'min': 0, 'max': controller_params.pid_theta['output_limit']},
                        'kd': {'min': 0, 'max': controller_params.pid_theta['output_limit']}
                    }
                }
            }
        }
    
    def _handle_get_status(self, payload: Dict) -> Dict:
        """处理状态查询"""
        status = self.get_system_status()
        return {'status': 'success', 'data': status}
    
    def get_system_status(self) -> Dict:
        """获取系统状态"""
        return {
            'is_running': self.is_running,
            'current_mode': self.current_mode
        }
    
    def update_parameters(self, params: Dict) -> bool:
        """在线更新参数"""
        try:
            self.control_engine.update_controller_params(params)
            return True
        except Exception as e:
            log.error(f"参数更新失败: {e}")
            return False
    
    def _control_loop(self):
        """控制循环（10Hz）"""
        control_frequency = self.config.get('control_frequency', 10.0)
        dt = 1.0 / control_frequency

        while self._gateway_active:
            try:
                if not self.is_running:
                    time.sleep(dt)
                    continue

                if not (self.modbus_client and self.modbus_client.is_connected):
                    time.sleep(dt)
                    continue

                sensor_raw = self.modbus_client.read_sensor_data()
                if not sensor_raw:
                    time.sleep(dt)
                    continue

                angles = sensor_raw.get('angles')
                rope_lengths = sensor_raw.get('rope_lengths')
                if angles is None:
                    angles = np.zeros(8)
                if rope_lengths is None:
                    rope_lengths = np.zeros(4)

                sensor_data = SensorData(
                    gps_x=sensor_raw.get('gps_x', 0.0),
                    gps_y=sensor_raw.get('gps_y', 0.0),
                    gps_theta=sensor_raw.get('gps_theta', 0.0),
                    imu_accel_x=sensor_raw.get('imu_accel_x', 0.0),
                    imu_accel_y=sensor_raw.get('imu_accel_y', 0.0),
                    imu_omega=sensor_raw.get('imu_omega', 0.0),
                    angles=angles,
                    rope_lengths=rope_lengths,
                    timestamp=time.time()
                )

                control_output = self.control_engine.compute_control(
                    sensor_data, self._current_control_target
                )
                motor_torques = control_output.motor_torques

                self.modbus_client.write_motor_torques(motor_torques)
                self.current_motor_torques = motor_torques

            except Exception as e:
                log.error(f"控制循环错误: {e}")

            time.sleep(dt)
    
    def _state_pusher_loop(self):
        """状态推送循环（1Hz）"""
        push_frequency = self.config.get('state_push_frequency', 1.0)
        dt = 1.0 / push_frequency
        max_trajectory_points = 100

        if not hasattr(self, 'trajectory_history'):
            self.trajectory_history = []

        while self._gateway_active:
            try:
                system_state = self._get_complete_system_state()

                # 仅在运行时记录轨迹
                # TODO: 历史轨迹定期保存至数据库
                if self.is_running and system_state:
                    if system_state.vessel_state and system_state.vessel_state.x is not None:
                        self.trajectory_history.append([
                            float(system_state.vessel_state.x),
                            float(system_state.vessel_state.y)
                        ])
                        if len(self.trajectory_history) > max_trajectory_points:
                            self.trajectory_history = self.trajectory_history[-max_trajectory_points:]

                # 仅在有WebSocket客户端连接时推送状态
                if self.websocket_server and self.websocket_server.get_client_count() > 0:
                    if self.ws_runner and system_state:
                        state_dict = system_state.to_dict()
                        self.ws_runner.broadcast_state(state_dict)

            except Exception as e:
                log.error(f"状态推送错误: {e}")

            time.sleep(dt)
    
    def _get_complete_system_state(self):
        """获取完整系统状态"""
        timestamp = time.time()
        anchor_points = self._get_anchor_points()
        
        # 获取船体状态
        vessel_state = self._get_vessel_state()
        
        # 获取电机状态
        motor_state = self._get_motor_state()
        
        # 获取轨迹数据
        target_trajectory = self._get_target_trajectory()
        current_trajectory = self._get_current_trajectory()
        
        return SystemState(
            is_running=self.is_running,
            current_mode=self.current_mode,
            timestamp=timestamp,
            anchor_points=anchor_points,
            vessel_state=vessel_state,
            motor_state=motor_state,
            target_trajectory=target_trajectory,
            current_trajectory=current_trajectory
        )
    
    def _get_anchor_points(self) -> list:
        """获取锚点位置"""
        default_anchors = [
            [-150.0, -150.0],
            [150.0, -150.0],
            [-150.0, 150.0],
            [150.0, 150.0]
        ]
        
        if hasattr(vessel_params, 'anchor_points'):
            anchors = vessel_params.anchor_points.tolist() if isinstance(vessel_params.anchor_points, np.ndarray) else vessel_params.anchor_points
        else:
            anchors = default_anchors
        
        return anchors
    
    def _get_vessel_state(self):
        """获取船体状态"""
        default_state = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        try:
            # 尝试从Modbus读取
            if self.modbus_client and self.modbus_client.is_connected:
                sensor_data = self.modbus_client.read_sensor_data()
                if sensor_data:
                    x = sensor_data.get('gps_x', 0.0)
                    y = sensor_data.get('gps_y', 0.0)
                    theta = sensor_data.get('gps_theta', 0.0)
                    vx = sensor_data.get('vx', 0.0)
                    vy = sensor_data.get('vy', 0.0)
                    omega = sensor_data.get('omega', 0.0)
                    return VesselState(x, y, theta, vx, vy, omega)
            else:
                log.warning("未连接到PLC Modbus Server， 无法读取船体状态")
        except Exception as e:
                log.error(f"读取船体状态失败: {e}")
        
        # 返回默认状态
        return VesselState(*default_state)
    
    def _get_motor_state(self):
        """获取电机状态"""
        default_torques = [0.0, 0.0, 0.0, 0.0]
        default_tensions = [0.0, 0.0, 0.0, 0.0]
        
        try:
            # 从控制模块获取或使用保存的值
            if hasattr(self, 'current_motor_torques'):
                torques = self.current_motor_torques.tolist() if isinstance(self.current_motor_torques, np.ndarray) else self.current_motor_torques
            else:
                torques = default_torques
            
            # 简化：假设张力与扭矩成正比
            tensions = [abs(t) * 10.0 for t in torques]
            
            return MotorState(torques, tensions)
        except Exception as e:
            log.error(f"读取电机状态失败: {e}")
        
        return MotorState(default_torques, default_tensions)
    
    def _get_target_trajectory(self) -> list:
        """获取目标轨迹 - 客户端直接管理，不再从服务器推送"""
        return []
    
    def _get_current_trajectory(self) -> list:
        """获取当前轨迹（历史位置）"""
        try:
            if hasattr(self, 'trajectory_history'):
                return self.trajectory_history
            else:
                self.trajectory_history = []
                return self.trajectory_history
        except Exception as e:
            log.error(f"读取当前轨迹失败: {e}")
            return []
    
    def set_control_engine(self, control_engine):
        """设置控制模块接口"""
        self.control_engine = control_engine
    
    def set_modbus_client(self, modbus_client):
        """设置Modbus客户端"""
        self.modbus_client = modbus_client
    
    def set_websocket_server(self, websocket_server):
        """设置WebSocket服务器"""
        self.websocket_server = websocket_server
        self.ws_runner = WebSocketServerRunner(websocket_server)
    
    def set_database(self, database):
        """设置数据库"""
        self.database = database
