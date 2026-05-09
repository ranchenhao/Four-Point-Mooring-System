"""
通信协议定义
定义WebSocket和ModbusTCP通信协议
"""

from dataclasses import dataclass, asdict
from typing import Dict, Any, List, Optional
import json
from enum import Enum
import numpy as np


class CommandType(Enum):
    """指令类型"""
    START = "start"
    STOP = "stop"
    SET_MODE = "set_mode"
    LOAD_PATH = "load_path"
    MANUAL_CONTROL = "manual_control"


class MessageType(Enum):
    """消息类型"""
    COMMAND = "command"
    RESPONSE = "response"
    STATUS = "status"
    STATE = "state"
    ERROR = "error"
    INFO = "info"


@dataclass
class WebSocketProtocol:
    """
    WebSocket通信协议
    
    客户端 → 服务器 (JSON):
    {
        "type": "command",
        "command": "start|stop|set_mode|...",
        "payload": {...}
    }
    
    服务器 → 客户端 (JSON):
    {
        "type": "response|status|state|error",
        "data": {...},
        "timestamp": 1234567890.123
    }
    """
    
    @staticmethod
    def encode_command(command: str, payload: Dict) -> str:
        """编码客户端指令"""
        return json.dumps({
            "type": "command",
            "command": command,
            "payload": payload
        })
    
    @staticmethod
    def encode_response(message_type: str, data: Dict, timestamp: float) -> str:
        """编码服务器响应"""
        return json.dumps({
            "type": message_type,
            "data": data,
            "timestamp": timestamp
        })
    
    @staticmethod
    def decode_message(message: str) -> Dict:
        """解码消息"""
        return json.loads(message)


@dataclass
class VesselState:
    """船体状态数据结构"""
    x: float
    y: float
    theta: float
    vx: float
    vy: float
    omega: float
    
    def to_dict(self) -> Dict:
        """转换为字典"""
        return {
            'x': self.x,
            'y': self.y,
            'theta': self.theta,
            'vx': self.vx,
            'vy': self.vy,
            'omega': self.omega
        }


@dataclass
class MotorState:
    """电机状态数据结构"""
    torques: List[float]  # 4个电机的扭矩
    rope_tensions: List[float]  # 4根缆绳的张力
    
    def to_dict(self) -> Dict:
        """转换为字典"""
        return {
            'torques': self.torques,
            'rope_tensions': self.rope_tensions
        }


@dataclass
class SystemState:
    """系统完整状态数据结构"""
    # 系统状态
    is_running: bool
    current_mode: str
    timestamp: float
    
    # 锚点位置
    anchor_points: List[List[float]]  # 4个锚点位置 [[x1,y1], [x2,y2], ...]
    
    # 船体状态
    vessel_state: VesselState
    
    # 电机状态
    motor_state: MotorState
    
    # 轨迹数据
    target_trajectory: Optional[List[List[float]]]  # 目标轨迹 [[x,y], ...]
    current_trajectory: Optional[List[List[float]]]  # 当前轨迹 [[x,y], ...]
    
    # 配置信息
    config: Optional[Dict] = None  # 系统配置信息
    
    def to_dict(self) -> Dict:
        """转换为字典"""
        result = {
            'is_running': self.is_running,
            'current_mode': self.current_mode,
            'timestamp': self.timestamp,
            'anchor_points': self.anchor_points,
            'vessel_state': self.vessel_state.to_dict(),
            'motor_state': self.motor_state.to_dict(),
            'target_trajectory': self.target_trajectory,
            'current_trajectory': self.current_trajectory
        }
        if self.config:
            result['config'] = self.config
        return result


@dataclass
class ModbusRegisterMap:
    """
    ModbusTCP寄存器映射
    
    输入寄存器 (Read Only, 40001-49999):
    40001-40006: 船体状态 [x, y, theta, vx, vy, omega] (float32)
    40007-40014: 传感器原始数据 (float32)
    40015-40022: 滤波后数据 (float32)
    
    保持寄存器 (Read/Write, 00001-09999):
    00001-00004: 电机扭矩 [T1, T2, T3, T4] (float32)
    00005: 控制模式 (uint16)
    00006-00008: 目标状态 (float32)
    """
    # 输入寄存器
    REG_VESSEL_STATE_START = 40001
    REG_SENSOR_DATA_START = 40007
    REG_FILTERED_STATE_START = 40015
    
    # 保持寄存器
    REG_MOTOR_TORQUES_START = 1
    REG_CONTROL_MODE = 5
    REG_TARGET_STATE_START = 6
    
    # 数据格式
    FLOAT32_SIZE = 2  # 2个16位寄存器
    UINT16_SIZE = 1
    
    @classmethod
    def get_vessel_state_regs(cls):
        """获取船体状态寄存器范围"""
        return (cls.REG_VESSEL_STATE_START, cls.REG_VESSEL_STATE_START + 5 * cls.FLOAT32_SIZE)
    
    @classmethod
    def get_motor_torque_regs(cls):
        """获取电机扭矩寄存器范围"""
        return (cls.REG_MOTOR_TORQUES_START, cls.REG_MOTOR_TORQUES_START + 4 * cls.FLOAT32_SIZE)
