/**
 * UI更新模块
 * 实时更新数据面板显示
 */

export class UIUpdater {
    constructor() {
        this.elements = this.cacheElements();
    }
    
    /**
     * 缓存DOM元素
     */
    cacheElements() {
        return {
            // 系统状态
            systemRunning: document.getElementById('systemRunning'),
            systemMode: document.getElementById('systemMode'),
            
            // 船舶状态
            vesselX: document.getElementById('vesselX'),
            vesselY: document.getElementById('vesselY'),
            vesselTheta: document.getElementById('vesselTheta'),
            vesselVX: document.getElementById('vesselVX'),
            vesselVY: document.getElementById('vesselVY'),
            vesselOmega: document.getElementById('vesselOmega'),
            
            // 锚点位置
            anchor1: document.getElementById('anchor1'),
            anchor2: document.getElementById('anchor2'),
            anchor3: document.getElementById('anchor3'),
            anchor4: document.getElementById('anchor4'),
            
            // 电机状态
            motor1Torque: document.getElementById('motor1Torque'),
            motor2Torque: document.getElementById('motor2Torque'),
            motor3Torque: document.getElementById('motor3Torque'),
            motor4Torque: document.getElementById('motor4Torque'),
            
            // 缆绳张力
            rope1Tension: document.getElementById('rope1Tension'),
            rope2Tension: document.getElementById('rope2Tension'),
            rope3Tension: document.getElementById('rope3Tension'),
            rope4Tension: document.getElementById('rope4Tension')
        };
    }
    
    /**
     * 更新所有UI元素
     * @param {Object} stateData - 系统状态数据
     */
    update(stateData) {
        if (!stateData) return;
        
        this.updateSystemStatus(stateData);
        this.updateVesselState(stateData.vessel_state);
        this.updateAnchorPoints(stateData.anchor_points);
        this.updateMotorState(stateData.motor_state);
    }
    
    /**
     * 更新系统状态
     * @param {Object} stateData - 系统状态数据
     */
    updateSystemStatus(stateData) {
        // 运行状态
        if (this.elements.systemRunning) {
            const isRunning = stateData.is_running || false;
            this.elements.systemRunning.textContent = isRunning ? '运行中' : '停止';
            this.elements.systemRunning.style.color = isRunning ? '#27ae60' : '#e74c3c';
        }
        
        // 控制模式
        if (this.elements.systemMode) {
            const mode = stateData.current_mode || 'MANUAL';
            const modeText = mode === 'AUTO' ? '自动' : '手动';
            this.elements.systemMode.textContent = modeText;
        }
    }
    
    /**
     * 更新船舶状态
     * @param {Object} vesselState - 船舶状态
     */
    updateVesselState(vesselState) {
        if (!vesselState) return;
        
        this.updateElement(this.elements.vesselX, vesselState.x, 2);
        this.updateElement(this.elements.vesselY, vesselState.y, 2);
        const thetaInDegrees = vesselState.theta * 180 / Math.PI;
        this.updateElement(this.elements.vesselTheta, thetaInDegrees, 2);
        this.updateElement(this.elements.vesselVX, vesselState.vx, 2);
        this.updateElement(this.elements.vesselVY, vesselState.vy, 2);
        const omegaInDegPerSec = vesselState.omega * 180 / Math.PI;
        this.updateElement(this.elements.vesselOmega, omegaInDegPerSec, 2);
    }
    
    /**
     * 更新锚点位置
     * @param {Array} anchorPoints - 锚点位置数组
     */
    updateAnchorPoints(anchorPoints) {
        if (!anchorPoints || anchorPoints.length < 4) return;
        
        this.updateCoordinate(this.elements.anchor1, anchorPoints[0]);
        this.updateCoordinate(this.elements.anchor2, anchorPoints[1]);
        this.updateCoordinate(this.elements.anchor3, anchorPoints[2]);
        this.updateCoordinate(this.elements.anchor4, anchorPoints[3]);
    }
    
    /**
     * 更新电机状态
     * @param {Object} motorState - 电机状态
     */
    updateMotorState(motorState) {
        if (!motorState) return;
        
        const torques = motorState.torques || [0, 0, 0, 0];
        const tensions = motorState.rope_tensions || [0, 0, 0, 0];
        
        // 电机扭矩
        this.updateElement(this.elements.motor1Torque, torques[0], 2);
        this.updateElement(this.elements.motor2Torque, torques[1], 2);
        this.updateElement(this.elements.motor3Torque, torques[2], 2);
        this.updateElement(this.elements.motor4Torque, torques[3], 2);
        
        // 缆绳张力
        this.updateElement(this.elements.rope1Tension, tensions[0], 2);
        this.updateElement(this.elements.rope2Tension, tensions[1], 2);
        this.updateElement(this.elements.rope3Tension, tensions[2], 2);
        this.updateElement(this.elements.rope4Tension, tensions[3], 2);
    }
    
    /**
     * 更新单个元素
     * @param {HTMLElement} element - DOM元素
     * @param {number} value - 数值
     * @param {number} decimals - 小数位数
     */
    updateElement(element, value, decimals = 2) {
        if (element && value !== undefined) {
            element.textContent = value.toFixed(decimals);
        }
    }
    
    /**
     * 更新坐标显示
     * @param {HTMLElement} element - DOM元素
     * @param {Array} coord - 坐标 [x, y]
     */
    updateCoordinate(element, coord) {
        if (element && coord && coord.length >= 2) {
            element.textContent = `(${coord[0].toFixed(2)}, ${coord[1].toFixed(2)})`;
        }
    }
}

/**
 * 创建UI更新器实例
 */
export function createUIUpdater() {
    return new UIUpdater();
}