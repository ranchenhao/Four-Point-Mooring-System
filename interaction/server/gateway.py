"""
交互服务器主网关
"""

from enum import Enum
from typing import Dict, List, Optional
from dataclasses import dataclass
import threading
import time
from ..communication.protocol import CommandType, MessageType, ServerMessage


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
        self.is_running = False
        self.control_api = None
        self.modbus_client = None
        self.websocket_server = None
        self.database = None
        
        self.current_mode = "MANUAL"
        self.current_target = None
        self.control_thread = None
        self.state_pusher_thread = None
        
        print("交互网关初始化完成")
    
    def start(self) -> None:
        """启动网关"""
        self.is_running = True
        
        # 启动控制循环线程
        self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()
        
        # 启动状态推送线程
        self.state_pusher_thread = threading.Thread(target=self._state_pusher_loop, daemon=True)
        self.state_pusher_thread.start()
        
        print("交互网关已启动")
    
    def stop(self) -> None:
        """停止网关"""
        self.is_running = False
        
        if self.control_thread:
            self.control_thread.join(timeout=2.0)
        
        if self.state_pusher_thread:
            self.state_pusher_thread.join(timeout=2.0)
        
        print("交互网关已停止")
    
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
        return {'status': 'success', 'message': 'System stopped'}
    
    def _handle_set_mode(self, payload: Dict) -> Dict:
        """处理模式切换指令"""
        mode = payload.get('mode', 'MANUAL')
        self.current_mode = mode
        
        if self.control_api:
            from control.utils.data_structs import ControlMode
            control_mode = ControlMode.MANUAL if mode == 'MANUAL' else ControlMode.AUTO
            self.control_api.set_mode(control_mode)
        
        return {'status': 'success', 'mode': mode}
    
    def _handle_set_target_velocity(self, payload: Dict) -> Dict:
        """处理目标速度设置"""
        velocity = payload.get('velocity', 0.5)
        return {'status': 'success', 'velocity': velocity}
    
    def _handle_load_path(self, payload: Dict) -> Dict:
        """处理路径加载"""
        waypoints = payload.get('waypoints', [])
        if self.control_api:
            from control.utils.data_structs import PathWaypoint
            wp_objects = [PathWaypoint(**wp) for wp in waypoints]
            self.control_api.load_path(wp_objects)
        return {'status': 'success', 'waypoints_count': len(waypoints)}
    
    def _handle_manual_control(self, payload: Dict) -> Dict:
        """处理手动控制"""
        velocity_cmd = payload.get('velocity_cmd')
        heading_cmd = payload.get('heading_cmd')
        self.current_target = {
            'manual_velocity_cmd': velocity_cmd,
            'manual_heading_cmd': heading_cmd
        }
        return {'status': 'success'}
    
    def _handle_update_params(self, payload: Dict) -> Dict:
        """处理参数更新"""
        if self.control_api:
            self.control_api.update_controller_params(payload)
        return {'status': 'success'}
    
    def _handle_get_status(self, payload: Dict) -> Dict:
        """处理状态查询"""
        status = self.get_system_status()
        return {'status': 'success', 'data': status}
    
    def get_system_status(self) -> Dict:
        """获取系统状态"""
        return {
            'is_running': self.is_running,
            'current_mode': self.current_mode,
            'control_api_initialized': self.control_api is not None
        }
    
    def update_parameters(self, params: Dict) -> bool:
        """在线更新参数"""
        try:
            if self.control_api:
                self.control_api.update_controller_params(params)
            return True
        except Exception as e:
            print(f"参数更新失败: {e}")
            return False
    
    def _control_loop(self):
        """控制循环（10Hz）"""
        control_frequency = self.config.get('control_frequency', 10.0)
        dt = 1.0 / control_frequency
        
        while self.is_running:
            try:
                # 1. 读取Modbus寄存器（传感器数据）
                # sensor_data = self.modbus_client.read_sensor_data()
                
                # 2. 调用控制模块
                # control_output = self.control_api.compute_control(sensor_data, target)
                
                # 3. 写入Modbus寄存器（电机扭矩）
                # self.modbus_client.write_motor_torques(control_output.motor_torques)
                
                # 4. 存储数据到数据库
                # self.database.insert_sensor_data(sensor_data)
                # self.database.insert_control_output(control_output)
                
                pass
                
            except Exception as e:
                print(f"控制循环错误: {e}")
            
            time.sleep(dt)
    
    def _state_pusher_loop(self):
        """状态推送循环（1Hz）"""
        push_frequency = self.config.get('state_push_frequency', 1.0)
        dt = 1.0 / push_frequency
        
        while self.is_running:
            try:
                # 1. 获取当前状态
                # status = self.control_api.get_controller_status()
                # internal_state = self.control_api.get_internal_state()
                
                # 2. 推送到WebSocket客户端
                # self.websocket_server.broadcast_state(status, internal_state)
                
                pass
                
            except Exception as e:
                print(f"状态推送错误: {e}")
            
            time.sleep(dt)
    
    def set_control_api(self, control_api):
        """设置控制模块接口"""
        self.control_api = control_api
    
    def set_modbus_client(self, modbus_client):
        """设置Modbus客户端"""
        self.modbus_client = modbus_client
    
    def set_websocket_server(self, websocket_server):
        """设置WebSocket服务器"""
        self.websocket_server = websocket_server
    
    def set_database(self, database):
        """设置数据库"""
        self.database = database
