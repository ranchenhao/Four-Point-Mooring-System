"""
Interaction Module - 交互模块
包含客户端和服务器，负责通信和调度
"""

from .server.gateway import InteractionGateway
from .server.communication.protocol import (
    CommandType, MessageType, WebSocketProtocol, ModbusRegisterMap
)

__all__ = [
    'InteractionGateway',
    'CommandType',
    'MessageType',
    'WebSocketProtocol',
    'ModbusRegisterMap'
]
