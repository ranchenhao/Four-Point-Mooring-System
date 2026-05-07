/**
 * 输入验证模块
 * 验证用户输入的有效性
 */

export class InputValidator {
    constructor() {
        // 参数配置（从服务器获取或使用默认值）
        this.config = {
            maxVelocity: 2.0,
            maxAngularVelocity: 1.0,
            minVelocity: 0.0,
            
            // PID参数范围
            pid: {
                kp: { min: 0, max: 100000 },
                ki: { min: 0, max: 100000 },
                kd: { min: 0, max: 200000 }
            },
            
            // 电机参数范围
            motor: {
                max_torque: { min: 0, max: 100000 },
                max_speed: { min: 0, max: 10 }
            }
        };
    }
    
    /**
     * 验证速度输入
     * @param {string} value - 输入值
     * @param {HTMLElement} errorElement - 错误显示元素
     * @returns {number|null} 验证通过返回数值，否则返回null
     */
    validateVelocity(value, errorElement) {
        const numValue = parseFloat(value);
        
        if (isNaN(numValue)) {
            this.showError(errorElement, '请输入有效的数字');
            return null;
        }
        
        if (numValue < this.config.minVelocity) {
            this.showError(errorElement, `速度不能小于 ${this.config.minVelocity} m/s`);
            return null;
        }
        
        if (numValue > this.config.maxVelocity) {
            this.showError(errorElement, `速度不能超过 ${this.config.maxVelocity} m/s`);
            return null;
        }
        
        this.clearError(errorElement);
        return numValue;
    }
    
    /**
     * 验证参数输入
     * @param {string} param - 参数名称
     * @param {string} value - 输入值
     * @param {HTMLElement} errorElement - 错误显示元素
     * @returns {number|null} 验证通过返回数值，否则返回null
     */
    validateParameter(param, value, errorElement) {
        const numValue = parseFloat(value);
        
        if (isNaN(numValue)) {
            this.showError(errorElement, '请输入有效的数字');
            return null;
        }
        
        const range = this.getParameterRange(param);
        
        if (range) {
            if (numValue < range.min) {
                this.showError(errorElement, `值不能小于 ${range.min}`);
                return null;
            }
            
            if (numValue > range.max) {
                this.showError(errorElement, `值不能超过 ${range.max}`);
                return null;
            }
        }
        
        this.clearError(errorElement);
        return numValue;
    }
    
    /**
     * 获取参数范围
     * @param {string} param - 参数名称
     * @returns {Object|null} 范围对象 {min, max}
     */
    getParameterRange(param) {
        // PID参数
        if (param.startsWith('pid_') && param.includes('_kp')) {
            return this.config.pid.kp;
        }
        if (param.startsWith('pid_') && param.includes('_ki')) {
            return this.config.pid.ki;
        }
        if (param.startsWith('pid_') && param.includes('_kd')) {
            return this.config.pid.kd;
        }
        
        // 电机参数
        if (param === 'motor_max_torque') {
            return this.config.motor.max_torque;
        }
        if (param === 'motor_max_speed') {
            return this.config.motor.max_speed;
        }
        
        return null;
    }
    
    /**
     * 验证摇杆输入
     * @param {number} x - X轴值
     * @param {number} y - Y轴值
     * @returns {boolean} 是否有效
     */
    validateJoystick(x, y) {
        return x >= -1 && x <= 1 && y >= -1 && y <= 1;
    }
    
    /**
     * 验证角速度输入
     * @param {number} omega - 角速度值
     * @returns {boolean} 是否有效
     */
    validateAngularVelocity(omega) {
        return omega >= -1 && omega <= 1;
    }
    
    /**
     * 显示错误信息
     * @param {HTMLElement} errorElement - 错误显示元素
     * @param {string} message - 错误信息
     */
    showError(errorElement, message) {
        if (errorElement) {
            errorElement.textContent = message;
            errorElement.style.display = 'block';
        }
    }
    
    /**
     * 清除错误信息
     * @param {HTMLElement} errorElement - 错误显示元素
     */
    clearError(errorElement) {
        if (errorElement) {
            errorElement.textContent = '';
            errorElement.style.display = 'none';
        }
    }
    
    /**
     * 更新配置
     * @param {Object} newConfig - 新配置
     */
    updateConfig(newConfig) {
        this.config = { ...this.config, ...newConfig };
    }

    /**
     * 从服务器设置配置
     * @param {Object} serverConfig - 服务器返回的配置
     */
    setConfigFromServer(serverConfig) {
        if (!serverConfig) return;

        if (serverConfig.velocity) {
            this.config.maxVelocity = serverConfig.velocity.max_velocity || this.config.maxVelocity;
            this.config.maxAngularVelocity = serverConfig.velocity.max_angular_velocity || this.config.maxAngularVelocity;
            this.config.minVelocity = serverConfig.velocity.min_velocity !== undefined ? serverConfig.velocity.min_velocity : this.config.minVelocity;
        }

        if (serverConfig.motor) {
            this.config.motor.max_torque = serverConfig.motor.max_torque || this.config.motor.max_torque;
            this.config.motor.max_speed = serverConfig.motor.max_speed || this.config.motor.max_speed;
        }

        if (serverConfig.pid) {
            const pidX = serverConfig.pid.x || {};
            const pidY = serverConfig.pid.y || {};
            const pidTheta = serverConfig.pid.theta || {};

            this.config.pid.kp = {
                min: Math.min(pidX.kp?.min || 0, pidY.kp?.min || 0, pidTheta.kp?.min || 0),
                max: Math.max(pidX.kp?.max || 100000, pidY.kp?.max || 100000, pidTheta.kp?.max || 100000)
            };
            this.config.pid.ki = {
                min: Math.min(pidX.ki?.min || 0, pidY.ki?.min || 0, pidTheta.ki?.min || 0),
                max: Math.max(pidX.ki?.max || 100000, pidY.ki?.max || 100000, pidTheta.ki?.max || 100000)
            };
            this.config.pid.kd = {
                min: Math.min(pidX.kd?.min || 0, pidY.kd?.min || 0, pidTheta.kd?.min || 0),
                max: Math.max(pidX.kd?.max || 200000, pidY.kd?.max || 200000, pidTheta.kd?.max || 200000)
            };
        }

        console.log('验证器配置已更新:', this.config);
    }
}

/**
 * 创建输入验证器实例
 */
export function createInputValidator() {
    return new InputValidator();
}