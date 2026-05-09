/**
 * 输入验证模块
 * 验证用户输入的有效性
 */

export class InputValidator {
    constructor() {
        this.config = {};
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
}

/**
 * 创建输入验证器实例
 */
export function createInputValidator() {
    return new InputValidator();
}