/**
 * WebSocket通信客户端
 * 与服务器进行WebSocket通信
 */

export class WebSocketClient {
    constructor(url) {
        this.url = url;
        this.ws = null;
        this.reconnectInterval = 3000; // 重连间隔
        this.autoReconnect = true;
        this.isConnecting = false;
        
        // 消息处理器
        this.messageHandlers = {
            state: [],
            response: [],
            error: [],
            info: []
        };
        
        // 连接状态回调
        this.connectionHandlers = [];
        
        console.log(`WebSocket客户端初始化完成: ${url}`);
    }
    
    connect() {
        if (this.isConnecting || (this.ws && this.ws.readyState === WebSocket.OPEN)) {
            return;
        }
        
        this.isConnecting = true;
        
        try {
            const ws = new WebSocket(this.url);
            this.ws = ws;
            
            ws.onopen = () => {
                if (ws !== this.ws) return;
                console.log('WebSocket连接已建立');
                this.isConnecting = false;
                this.notifyConnectionHandlers(true);
            };
            
            ws.onmessage = (event) => {
                if (ws !== this.ws) return;
                this.handleMessage(event.data);
            };
            
            ws.onerror = (error) => {
                if (ws !== this.ws) return;
                console.error('WebSocket错误:', error);
            };
            
            ws.onclose = (event) => {
                if (ws !== this.ws) return;
                console.log('WebSocket连接已关闭:', event.code, event.reason);
                this.isConnecting = false;
                this.notifyConnectionHandlers(false);
                
                if (this.autoReconnect) {
                    console.log('尝试重新连接...');
                    setTimeout(() => this.connect(), this.reconnectInterval);
                }
            };
            
        } catch (error) {
            console.error('WebSocket连接失败:', error);
            this.isConnecting = false;
            this.notifyConnectionHandlers(false);
        }
    }
    
    disconnect() {
        this.autoReconnect = false;
        if (this.ws) {
            this.ws.close();
        }
    }
    
    sendCommand(command, payload = {}) {
        if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
            console.error('WebSocket未连接，无法发送命令');
            alert('未连接服务器，请刷新页面后重试');
            return false;
        }
        
        const message = {
            type: 'command',
            command: command,
            payload: payload
        };
        
        try {
            this.ws.send(JSON.stringify(message));
            console.log('发送命令:', command, payload);
            return true;
        } catch (error) {
            console.error('发送命令失败:', error);
            return false;
        }
    }
    
    handleMessage(message) {
        try {
            const data = JSON.parse(message);
            const messageType = data.type || 'unknown';
            
            console.log('收到消息:', messageType, data);
            
            // 调用对应的处理器
            if (this.messageHandlers[messageType]) {
                this.messageHandlers[messageType].forEach(handler => {
                    handler(data);
                });
            } else {
                console.warn('未知的消息类型:', messageType);
            }
            
        } catch (error) {
            console.error('解析消息失败:', error);
        }
    }
    
    // 消息处理器注册
    onState(handler) {
        this.messageHandlers.state.push(handler);
    }
    
    onResponse(handler) {
        this.messageHandlers.response.push(handler);
    }
    
    onError(handler) {
        this.messageHandlers.error.push(handler);
    }
    
    onInfo(handler) {
        this.messageHandlers.info.push(handler);
    }
    
    // 连接状态处理器注册
    onConnection(handler) {
        this.connectionHandlers.push(handler);
    }
    
    notifyConnectionHandlers(isConnected) {
        this.connectionHandlers.forEach(handler => {
            handler(isConnected);
        });
    }
    
    // 便捷命令方法
    startSystem() {
        return this.sendCommand('start', {});
    }
    
    stopSystem() {
        return this.sendCommand('stop', {});
    }
    
    setMode(mode) {
        return this.sendCommand('set_mode', { mode: mode });
    }
    
    setTargetVelocity(velocity) {
        return this.sendCommand('set_target_velocity', { velocity: velocity });
    }
    
    loadPath(waypoints) {
        return this.sendCommand('load_path', { waypoints: waypoints });
    }
    
    manualControl(velocityCmd, headingCmd) {
        return this.sendCommand('manual_control', {
            velocity_cmd: velocityCmd,
            heading_cmd: headingCmd
        });
    }
    
    updateParams(params) {
        return this.sendCommand('update_params', params);
    }

    getParams() {
        return this.sendCommand('get_params', {});
    }

    getStatus() {
        return this.sendCommand('get_status', {});
    }
    
    isConnected() {
        return this.ws && this.ws.readyState === WebSocket.OPEN;
    }
}

// 创建全局WebSocket客户端实例
let wsClient = null;

/**
 * 自动检测最佳WebSocket连接地址
 * @returns {string} WebSocket连接地址
 */
export function detectWebSocketURL() {
    const defaultURL = 'ws://localhost:8765';

    // 从URL参数获取WebSocket地址
    const urlParams = new URLSearchParams(window.location.search);
    const wsParam = urlParams.get('ws');
    if (wsParam) {
        console.log('从URL参数获取WebSocket地址:', wsParam);
        return wsParam;
    }

    // 检测当前页面访问方式
    const currentOrigin = window.location.origin;
    const currentHost = window.location.hostname;

    console.log('当前页面访问:', currentOrigin);
    console.log('当前主机:', currentHost);

    // 如果通过localhost访问，使用localhost的WebSocket
    if (currentHost === 'localhost' || currentHost === '127.0.0.1') {
        console.log('使用localhost WebSocket地址');
        return defaultURL;
    }

    // 如果通过IP地址访问，使用相同IP的WebSocket
    if (/^\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}$/.test(currentHost)) {
        const wsURL = `ws://${currentHost}:8765`;
        console.log('检测到IP地址访问，使用:', wsURL);
        return wsURL;
    }

    // 默认使用localhost
    console.log('使用默认WebSocket地址:', defaultURL);
    return defaultURL;
}

export function initWebSocket(url = null) {
    if (!url) {
        url = detectWebSocketURL();
    }
    console.log('初始化WebSocket客户端，地址:', url);
    wsClient = new WebSocketClient(url);
    wsClient.connect();
    return wsClient;
}

export function getWebSocketClient() {
    return wsClient;
}