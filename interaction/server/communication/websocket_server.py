"""
WebSocket服务器实现
提供WebSocket接口与Web客户端通信
"""

import asyncio
import websockets
import json
import logging
from typing import Set, Dict, Callable, Optional
from .protocol import WebSocketProtocol, MessageType


class AsyncWebSocketServer:
    """
    异步WebSocket服务器
    
    功能：
    - 接受多客户端连接
    - 广播状态更新
    - 接收客户端命令并路由
    - 管理客户端连接状态
    """
    
    def __init__(self, host: str = '0.0.0.0', port: int = 8765):
        """
        初始化WebSocket服务器
        
        参数:
            host: 监听地址
            port: 监听端口
        """
        self.host = host
        self.port = port
        self.clients: Set[websockets.WebSocketServerProtocol] = set()
        self.command_handler: Optional[Callable] = None
        self.server: Optional[websockets.WebSocketServer] = None
        self.is_running = False
        
        logging.basicConfig(level=logging.INFO)
        self.logger = logging.getLogger(__name__)
        
        self.logger.info(f"WebSocket服务器初始化完成 ({host}:{port})")
    
    async def start(self):
        """启动WebSocket服务器"""
        self.is_running = True
        self.server = await websockets.serve(
            self.handle_client,
            self.host,
            self.port
        )
        self.logger.info(f"WebSocket服务器已启动，监听 {self.host}:{self.port}")
    
    async def stop(self):
        """停止WebSocket服务器"""
        self.is_running = False
        
        if self.server:
            self.server.close()
            await self.server.wait_closed()
        
        for client in self.clients:
            try:
                await client.close()
            except Exception as e:
                self.logger.warning(f"关闭客户端连接时出错: {e}")
        
        self.clients.clear()
        self.logger.info("WebSocket服务器已停止")
    
    async def handle_client(self, websocket):
        client_addr = websocket.remote_address
        self.clients.add(websocket)

        try:
            async for message in websocket:
                await self.process_message(websocket, message)
        except websockets.exceptions.ConnectionClosed:
            pass
        except Exception as e:
            self.logger.error(f"处理客户端 {client_addr} 时出错: {e}")
        finally:
            self.clients.discard(websocket)
    
    async def process_message(self, websocket: websockets.WebSocketServerProtocol, message: str):
        """
        处理客户端消息
        
        参数:
            websocket: WebSocket连接对象
            message: 接收到的消息
        """
        try:
            decoded = WebSocketProtocol.decode_message(message)
            command_type = decoded.get('command')
            payload = decoded.get('payload', {})
            
            self.logger.debug(f"收到命令: {command_type}, payload: {payload}")
            
            if self.command_handler:
                response = self.command_handler(decoded)
                if response:
                    response_msg = WebSocketProtocol.encode_response(
                        MessageType.RESPONSE.value,
                        response,
                        asyncio.get_running_loop().time()
                    )
                    await websocket.send(response_msg)
            else:
                error_msg = WebSocketProtocol.encode_response(
                    MessageType.ERROR.value,
                    {'error': 'No command handler registered'},
                    asyncio.get_running_loop().time()
                )
                await websocket.send(error_msg)
                
        except json.JSONDecodeError:
            self.logger.error(f"JSON解析失败: {message}")
            error_msg = WebSocketProtocol.encode_response(
                MessageType.ERROR.value,
                {'error': 'Invalid JSON format'},
                asyncio.get_running_loop().time()
            )
            await websocket.send(error_msg)
        except Exception as e:
            self.logger.error(f"处理消息时出错: {e}")
            error_msg = WebSocketProtocol.encode_response(
                MessageType.ERROR.value,
                {'error': str(e)},
                asyncio.get_running_loop().time()
            )
            await websocket.send(error_msg)
    
    async def broadcast_state(self, state_data: Dict):
        """
        广播状态更新到所有连接的客户端
        
        参数:
            state_data: 状态数据字典
        """
        if not self.clients:
            return
        
        message = WebSocketProtocol.encode_response(
            MessageType.STATE.value,
            state_data,
            asyncio.get_running_loop().time()
        )
        
        disconnected_clients = set()
        
        for client in self.clients:
            try:
                await client.send(message)
            except (websockets.exceptions.ConnectionClosed, Exception) as e:
                self.logger.warning(f"发送状态到客户端失败: {e}")
                disconnected_clients.add(client)
        
        for client in disconnected_clients:
            self.clients.discard(client)
    
    async def broadcast_message(self, message_type: str, data: Dict):
        """
        广播任意消息到所有连接的客户端
        
        参数:
            message_type: 消息类型
            data: 消息数据
        """
        if not self.clients:
            return
        
        message = WebSocketProtocol.encode_response(
            message_type,
            data,
            asyncio.get_running_loop().time()
        )
        
        disconnected_clients = set()
        
        for client in self.clients:
            try:
                await client.send(message)
            except (websockets.exceptions.ConnectionClosed, Exception) as e:
                self.logger.warning(f"发送消息到客户端失败: {e}")
                disconnected_clients.add(client)
        
        for client in disconnected_clients:
            self.clients.discard(client)
    
    def set_command_handler(self, handler: Callable):
        """
        设置命令处理器
        
        参数:
            handler: 命令处理函数，接收命令字典，返回响应字典
        """
        self.command_handler = handler
        self.logger.info("命令处理器已设置")
    
    def get_client_count(self) -> int:
        """获取当前连接的客户端数量"""
        return len(self.clients)
    
    def is_client_connected(self) -> bool:
        """检查是否有客户端连接"""
        return len(self.clients) > 0


class WebSocketServerRunner:
    """
    WebSocket服务器运行器
    用于在同步环境中运行异步WebSocket服务器
    """
    
    def __init__(self, websocket_server: AsyncWebSocketServer):
        """
        初始化运行器
        
        参数:
            websocket_server: WebSocket服务器实例
        """
        self.websocket_server = websocket_server
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self.thread = None
    
    def start(self):
        """在独立线程中启动WebSocket服务器"""
        import threading
        
        def run_server():
            self.loop = asyncio.new_event_loop()
            asyncio.set_event_loop(self.loop)
            
            try:
                self.loop.run_until_complete(self.websocket_server.start())
                self.loop.run_forever()
            except Exception as e:
                self.websocket_server.logger.error(f"WebSocket服务器运行错误: {e}")
            finally:
                self.loop.close()
        
        self.thread = threading.Thread(target=run_server, daemon=True)
        self.thread.start()
        self.websocket_server.logger.info("WebSocket服务器运行器已启动")
    
    def stop(self):
        """停止WebSocket服务器"""
        if self.loop and self.loop.is_running():
            asyncio.run_coroutine_threadsafe(
                self.websocket_server.stop(),
                self.loop
            )
        
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2.0)
        
        self.websocket_server.logger.info("WebSocket服务器运行器已停止")
    
    def broadcast_state(self, state_data: Dict):
        """在同步环境中广播状态"""
        if self.loop and self.loop.is_running():
            asyncio.run_coroutine_threadsafe(
                self.websocket_server.broadcast_state(state_data),
                self.loop
            )