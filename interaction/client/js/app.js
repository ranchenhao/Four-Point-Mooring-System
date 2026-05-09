/**
 * 船舶定位控制系统主应用
 * 集成所有模块，协调系统功能
 */

import { initWebSocket, getWebSocketClient } from './websocket_client.js';
import { Joystick2D, Joystick1D } from './joystick.js';
import { createPathParser, generateSamplePathFile } from './path_parser.js';
import { createVesselVisualizer } from './visualization.js';
import { createUIUpdater } from './ui_updater.js';
import { createInputValidator } from './validation.js';
import { createParameterManager } from './param_manager.js';

class MarineControlApp {
    constructor() {
        this.wsClient = null;
        this.visualizer = null;
        this.uiUpdater = null;
        this.validator = null;
        this.paramManager = null;
        this.pathParser = null;
        
        this.joystick2D = null;
        this.joystick1D = null;
        
        this.isSystemRunning = false;
        this.currentMode = 'MANUAL';

        this._maxVelocity = 2.0;
        this._maxAngularVelocity = 1.0;
        this._paramsFetched = false;

        this.init();
    }
    
    init() {
        console.log('初始化船舶定位控制系统...');
        
        this.wsClient = initWebSocket();
        
        this.registerConnectionHandlers();
        this.registerMessageHandlers();
        
        try {
            this.visualizer = createVesselVisualizer('vesselChart');
        } catch (e) {
            console.error('可视化初始化失败:', e);
        }
        
        this.uiUpdater = createUIUpdater();
        this.validator = createInputValidator();
        this.paramManager = createParameterManager(this.validator);
        this.paramManager.setParameterUpdateCallback((params) => this.handleParameterUpdate(params));
        this.paramManager.init();
        this.pathParser = createPathParser();
        this.initJoysticks();
        this.bindEvents();
        
        if (this.wsClient.isConnected()) {
            this.updateConnectionStatus(true);
        }
        
        this._connCheckTimer = setInterval(() => {
            const connected = this.wsClient && this.wsClient.isConnected();
            const dot = document.getElementById('connectionStatus');
            const text = document.getElementById('connectionText');
            if (dot && text) {
                if (connected) {
                    dot.className = 'status-dot status-connected';
                    text.textContent = '已连接';
                } else {
                    dot.className = 'status-dot status-disconnected';
                    text.textContent = '未连接';
                }
            }
        }, 1000);
        
        console.log('系统初始化完成');
    }
    
    /**
     * 初始化摇杆
     */
    initJoysticks() {
        // 二轴摇杆 (XY方向控制)
        this.joystick2D = new Joystick2D(
            'joystick2D',
            'joystick2DHandle',
            { x: 'joystick2DX', y: 'joystick2DY' },
            (x, y) => this.handleJoystick2D(x, y)
        );
        
        // 单轴摇杆 (旋转控制)
        this.joystick1D = new Joystick1D(
            'joystick1D',
            'joystick1DHandle',
            { x: 'joystick1DX' },
            (value) => this.handleJoystick1D(value)
        );
        
        // 初始状态：禁用摇杆
        this.joystick2D.setEnabled(false);
        this.joystick1D.setEnabled(false);
    }
    
    /**
     * 绑定事件
     */
    bindEvents() {
        // 启停按钮
        const startStopBtn = document.getElementById('startStopBtn');
        if (startStopBtn) {
            startStopBtn.addEventListener('click', () => this.toggleSystem());
        }
        
        // 模式切换按钮
        const modeBtn = document.getElementById('modeBtn');
        if (modeBtn) {
            modeBtn.addEventListener('click', () => this.toggleMode());
        }
        
        // 目标速度设置
        const setVelocityBtn = document.getElementById('setVelocityBtn');
        if (setVelocityBtn) {
            setVelocityBtn.addEventListener('click', () => this.setTargetVelocity());
        }
        
        // 路径文件加载
        const loadPathBtn = document.getElementById('loadPathBtn');
        if (loadPathBtn) {
            loadPathBtn.addEventListener('click', () => this.loadPathFile());
        }
        
        // 获取系统状态
        const getStatusBtn = document.getElementById('getStatusBtn');
        if (getStatusBtn) {
            getStatusBtn.addEventListener('click', () => this.getSystemStatus());
        }
    }
    
    /**
     * 注册WebSocket消息处理器
     */
    registerMessageHandlers() {
        // 状态更新
        this.wsClient.onState((data) => {
            this.handleStateUpdate(data.data);
        });
        
        // 响应消息
        this.wsClient.onResponse((data) => {
            console.log('服务器响应:', data.data);
            this.handleResponse(data.data);
        });
        
        // 错误消息
        this.wsClient.onError((data) => {
            console.error('服务器错误:', data.data);
            this.showError(data.data.error);
        });
        
        // 信息消息
        this.wsClient.onInfo((data) => {
            console.log('服务器信息:', data.data);
        });
    }
    
    /**
     * 注册连接状态处理器
     */
    registerConnectionHandlers() {
        this.wsClient.onConnection((isConnected) => {
            this.updateConnectionStatus(isConnected);
            if (isConnected) {
                this.fetchParamsConfig();
            }
        });
    }

    /**
     * 获取参数配置
     */
    fetchParamsConfig() {
        if (!this.wsClient || !this.wsClient.isConnected() || this._paramsFetched) return;

        this._paramsFetched = true;
        this.wsClient.getParams();
        this.wsClient.onResponse((data) => {
            if (data.data && data.data.data) {
                this.validator.setConfigFromServer(data.data.data);
                if (data.data.data.pid) {
                    this.paramManager.setConfigFromServer(data.data.data.pid);
                }
                if (data.data.data.velocity) {
                    this.updateJoystickLimits(data.data.data.velocity);
                }
            }
        });
    }

    /**
     * 更新摇杆限制
     * @param {Object} velocityConfig - 速度配置
     */
    updateJoystickLimits(velocityConfig) {
        this._maxVelocity = velocityConfig.max_velocity || 2.0;
        this._maxAngularVelocity = velocityConfig.max_angular_velocity || 1.0;
    }
    
    /**
     * 处理状态更新
     * @param {Object} stateData - 状态数据
     */
    handleStateUpdate(stateData) {
        if (!stateData) return;
        
        if (this.visualizer) {
            this.visualizer.update(stateData);
        }
        
        this.uiUpdater.update(stateData);
        
        // 更新系统状态
        this.isSystemRunning = stateData.is_running || false;
        this.currentMode = stateData.current_mode || 'MANUAL';
        
        // 更新按钮状态
        this.updateButtonStates();
    }
    
    /**
     * 处理服务器响应
     * @param {Object} responseData - 响应数据
     */
    handleResponse(responseData) {
        if (responseData.status === 'success') {
            console.log('操作成功:', responseData);
        } else {
            console.error('操作失败:', responseData);
        }
    }
    
    /**
     * 更新连接状态
     * @param {boolean} isConnected - 是否连接
     */
    updateConnectionStatus(isConnected) {
        const statusDot = document.getElementById('connectionStatus');
        const statusText = document.getElementById('connectionText');
        
        if (isConnected) {
            statusDot.className = 'status-dot status-connected';
            statusText.textContent = '已连接';
        } else {
            statusDot.className = 'status-dot status-disconnected';
            statusText.textContent = '未连接';
        }
    }
    
    /**
     * 更新按钮状态
     */
    updateButtonStates() {
        // 更新启停按钮
        const startStopBtn = document.getElementById('startStopBtn');
        if (startStopBtn) {
            startStopBtn.textContent = this.isSystemRunning ? '停止系统' : '启动系统';
            startStopBtn.className = this.isSystemRunning ? 'btn btn-danger' : 'btn btn-primary';
        }
        
        // 更新模式按钮
        const modeBtn = document.getElementById('modeBtn');
        if (modeBtn) {
            const modeText = this.currentMode === 'AUTO' ? '切换到手动模式' : '切换到自动模式';
            modeBtn.textContent = modeText;
        }
        
        // 更新摇杆状态
        const isManualMode = this.currentMode === 'MANUAL' && this.isSystemRunning;
        this.joystick2D.setEnabled(isManualMode);
        this.joystick1D.setEnabled(isManualMode);
    }
    
    /**
     * 切换系统启停
     */
    toggleSystem() {
        if (this.isSystemRunning) {
            this.wsClient.stopSystem();
        } else {
            this.wsClient.startSystem();
        }
    }
    
    /**
     * 切换控制模式
     */
    toggleMode() {
        const newMode = this.currentMode === 'MANUAL' ? 'AUTO' : 'MANUAL';
        this.wsClient.setMode(newMode);
    }
    
    /**
     * 设置目标速度
     */
    setTargetVelocity() {
        const velocityInput = document.getElementById('targetVelocity');
        const errorElement = document.getElementById('velocityError');
        
        const validatedValue = this.validator.validateVelocity(
            velocityInput.value,
            errorElement
        );
        
        if (validatedValue !== null) {
            this.wsClient.setTargetVelocity(validatedValue);
        }
    }
    
    /**
     * 加载路径文件
     */
    async loadPathFile() {
        const fileInput = document.getElementById('pathFile');
        const displayElement = document.getElementById('pathFileName');

        if (!fileInput.files || fileInput.files.length === 0) {
            alert('请选择路径文件');
            return;
        }

        if (!this.wsClient || !this.wsClient.isConnected()) {
            alert('未连接服务器，请刷新页面后重试');
            return;
        }

        try {
            const waypoints = await this.pathParser.parseFile(fileInput.files[0]);

            if (waypoints && waypoints.length > 0) {
                // 直接在客户端显示目标轨迹
                const trajectory = waypoints.map(wp => [wp.x, wp.y]);
                if (this.visualizer) {
                    this.visualizer.setTargetTrajectory(trajectory);
                }

                // 发送到服务器
                this.wsClient.loadPath(waypoints);

                // 显示成功消息
                displayElement.textContent = `成功加载路径文件: ${fileInput.files[0].name} (${waypoints.length}个点)`;
                displayElement.style.color = '#27ae60';

                console.log(`成功加载 ${waypoints.length} 个路径点`);
            }
        } catch (error) {
            console.error('加载路径文件失败:', error);
            displayElement.textContent = `加载失败: ${error.message}`;
            displayElement.style.color = '#e74c3c';
            alert(`加载路径文件失败: ${error.message}`);
        }
    }
    
    /**
     * 处理二轴摇杆输入
     * @param {number} x - X轴值
     * @param {number} y - Y轴值
     */
    handleJoystick2D(x, y) {
        if (this.currentMode !== 'MANUAL' || !this.isSystemRunning) {
            return;
        }

        const velocityCmd = {
            x: x * this._maxVelocity,
            y: y * this._maxVelocity
        };

        this.sendManualCommand(velocityCmd);
    }
    
    /**
     * 处理单轴摇杆输入
     * @param {number} value - 摇杆值
     */
    handleJoystick1D(value) {
        if (this.currentMode !== 'MANUAL' || !this.isSystemRunning) {
            return;
        }

        const headingCmd = -value * this._maxAngularVelocity;

        this.sendManualCommand(null, headingCmd);
    }
    
    /**
     * 发送手动控制命令
     * @param {Object|null} velocityCmd - 速度命令
     * @param {number|null} headingCmd - 航向命令
     */
    sendManualCommand(velocityCmd = null, headingCmd = null) {
        this.wsClient.manualControl(velocityCmd, headingCmd);
    }
    
    /**
     * 处理参数更新
     * @param {Object} params - 参数对象
     */
    handleParameterUpdate(params) {
        this.wsClient.updateParams(params);
    }
    
    /**
     * 获取系统状态
     */
    getSystemStatus() {
        this.wsClient.getStatus();
    }
    
    /**
     * 显示错误信息
     * @param {string} message - 错误信息
     */
    showError(message) {
        alert(`错误: ${message}`);
    }
}

// 启动应用
document.addEventListener('DOMContentLoaded', () => {
    new MarineControlApp();
});