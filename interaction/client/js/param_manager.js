/**
 * 参数管理模块
 * 管理控制器参数的更新和显示
 */

export class ParameterManager {
    constructor(validator) {
        this.validator = validator;
        this.elements = this.cacheElements();
        this.currentParams = {};
        this.serverConfig = null;
    }
    
    /**
     * 设置服务器返回的PID参数配置
     * @param {Object} pidConfig - 服务器返回的pid配置
     */
    setConfigFromServer(pidConfig) {
        this.serverConfig = pidConfig;
    }
    
    /**
     * 缓存DOM元素
     */
    cacheElements() {
        return {
            paramSelect: document.getElementById('paramSelect'),
            paramValue: document.getElementById('paramValue'),
            updateParamBtn: document.getElementById('updateParamBtn'),
            paramError: document.getElementById('paramError')
        };
    }
    
    /**
     * 初始化参数选择器
     */
    init() {
        this.updatePlaceholder();
        
        // 监听选择变化
        if (this.elements.paramSelect) {
            this.elements.paramSelect.addEventListener('change', () => {
                this.updatePlaceholder();
            });
        }
        
        // 监听更新按钮
        if (this.elements.updateParamBtn) {
            this.elements.updateParamBtn.addEventListener('click', () => {
                this.handleUpdate();
            });
        }
    }
    
    /**
     * 更新输入框占位符
     */
    updatePlaceholder() {
        if (!this.elements.paramSelect || !this.elements.paramValue) return;
        
        const paramName = this.elements.paramSelect.value;
        const placeholder = this.getParamPlaceholder(paramName);
        this.elements.paramValue.placeholder = placeholder;
    }
    
    /**
     * 获取参数占位符文本
     * @param {string} paramName - 参数名称
     * @returns {string} 占位符文本
     */
    getParamPlaceholder(paramName) {
        const paramInfo = this.getParamInfo(paramName);
        if (paramInfo) {
            return `${paramInfo.description} (范围: ${paramInfo.min}-${paramInfo.max})`;
        }
        return '输入参数值';
    }
    
    /**
     * 获取参数信息
     * @param {string} paramName - 参数名称
     * @returns {Object|null} 参数信息
     */
    getParamInfo(paramName) {
        const defaultParams = {
            'pid_x_kp': { description: 'PID_X_KP', min: 0, max: 100000 },
            'pid_x_ki': { description: 'PID_X_KI', min: 0, max: 100000 },
            'pid_x_kd': { description: 'PID_X_KD', min: 0, max: 200000 },
            'pid_y_kp': { description: 'PID_Y_KP', min: 0, max: 100000 },
            'pid_y_ki': { description: 'PID_Y_KI', min: 0, max: 100000 },
            'pid_y_kd': { description: 'PID_Y_KD', min: 0, max: 200000 },
            'pid_theta_kp': { description: 'PID_THETA_KP', min: 0, max: 100000 },
            'pid_theta_ki': { description: 'PID_THETA_KI', min: 0, max: 100000 },
            'pid_theta_kd': { description: 'PID_THETA_KD', min: 0, max: 200000 },
            'motor_max_torque': { description: 'MOTOR_MAX_TORQUE', min: 0, max: 100000 },
            'motor_max_speed': { description: 'MOTOR_MAX_SPEED', min: 0, max: 10 }
        };
        
        const defaultInfo = defaultParams[paramName] || null;
        if (!defaultInfo || !this.serverConfig) {
            return defaultInfo;
        }
        
        const paramMap = {
            'pid_x_kp': ['x', 'kp'],
            'pid_x_ki': ['x', 'ki'],
            'pid_x_kd': ['x', 'kd'],
            'pid_y_kp': ['y', 'kp'],
            'pid_y_ki': ['y', 'ki'],
            'pid_y_kd': ['y', 'kd'],
            'pid_theta_kp': ['theta', 'kp'],
            'pid_theta_ki': ['theta', 'ki'],
            'pid_theta_kd': ['theta', 'kd']
        };
        
        const [axis, param] = paramMap[paramName] || [null, null];
        if (axis && param && this.serverConfig[axis] && this.serverConfig[axis][param]) {
            return {
                ...defaultInfo,
                min: this.serverConfig[axis][param].min,
                max: this.serverConfig[axis][param].max
            };
        }
        
        return defaultInfo;
    }
    
    /**
     * 处理参数更新
     */
    handleUpdate() {
        const paramName = this.elements.paramSelect.value;
        const paramValue = this.elements.paramValue.value;
        
        if (!paramValue) {
            this.validator.showError(this.elements.paramError, '请输入参数值');
            return;
        }
        
        const validatedValue = this.validator.validateParameter(
            paramName,
            paramValue,
            this.elements.paramError
        );
        
        if (validatedValue !== null) {
            const params = this.convertParamName(paramName, validatedValue);
            this.updateParameter(params);
        }
    }
    
    /**
     * 转换参数名称为服务器格式
     * @param {string} paramName - 参数名称
     * @param {number} value - 参数值
     * @returns {Object} 服务器格式参数
     */
    convertParamName(paramName, value) {
        const paramMap = {
            'pid_x_kp': ['pid_x', 'kp'],
            'pid_x_ki': ['pid_x', 'ki'],
            'pid_x_kd': ['pid_x', 'kd'],
            'pid_y_kp': ['pid_y', 'kp'],
            'pid_y_ki': ['pid_y', 'ki'],
            'pid_y_kd': ['pid_y', 'kd'],
            'pid_theta_kp': ['pid_theta', 'kp'],
            'pid_theta_ki': ['pid_theta', 'ki'],
            'pid_theta_kd': ['pid_theta', 'kd'],
            'motor_max_torque': ['motor', 'max_torque'],
            'motor_max_speed': ['motor', 'max_speed']
        };
        
        const [category, param] = paramMap[paramName] || [null, null];
        
        if (category && param) {
            return {
                [category]: {
                    [param]: value
                }
            };
        }
        
        return {};
    }
    
    /**
     * 更新参数（调用外部回调）
     * @param {Object} params - 参数对象
     */
    updateParameter(params) {
        console.log('更新参数:', params);
        // 这里会通过WebSocket发送到服务器
        // 参数更新会在主应用中处理
        this.onParameterUpdate(params);
    }
    
    /**
     * 设置参数更新回调
     * @param {Function} callback - 回调函数
     */
    setParameterUpdateCallback(callback) {
        this.onParameterUpdate = callback;
    }
    
    /**
     * 更新当前参数显示
     * @param {Object} params - 参数对象
     */
    updateCurrentParams(params) {
        this.currentParams = { ...this.currentParams, ...params };
    }
    
    /**
     * 获取当前参数
     * @returns {Object} 当前参数
     */
    getCurrentParams() {
        return this.currentParams;
    }
}

/**
 * 创建参数管理器实例
 */
export function createParameterManager(validator) {
    return new ParameterManager(validator);
}