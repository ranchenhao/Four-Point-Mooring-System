/**
 * 路径文件解析器
 * 解析路径点文件并验证数据
 */

export class PathParser {
    constructor() {
        this.requiredFields = ['x', 'y', 'theta', 'vx', 'vy', 'omega'];
        this.waypoints = [];
    }
    
    /**
     * 解析路径文件
     * @param {File} file - 文件对象
     * @returns {Promise<Array>} 解析的路径点数组
     */
    async parseFile(file) {
        return new Promise((resolve, reject) => {
            if (!file) {
                reject(new Error('未选择文件'));
                return;
            }
            
            // 检查文件扩展名
            if (!file.name.toLowerCase().endsWith('.txt')) {
                reject(new Error('文件格式错误，请选择.txt文件'));
                return;
            }
            
            const reader = new FileReader();
            
            reader.onload = (e) => {
                try {
                    const content = e.target.result;
                    const waypoints = this.parseContent(content);
                    resolve(waypoints);
                } catch (error) {
                    reject(error);
                }
            };
            
            reader.onerror = () => {
                reject(new Error('文件读取失败'));
            };
            
            reader.readAsText(file);
        });
    }
    
    /**
     * 解析文件内容
     * @param {string} content - 文件内容
     * @returns {Array} 路径点数组
     */
    parseContent(content) {
        const lines = content.trim().split('\n');
        this.waypoints = [];
        
        for (let i = 0; i < lines.length; i++) {
            const line = lines[i].trim();
            
            // 跳过空行和注释行
            if (!line || line.startsWith('#') || line.startsWith('//')) {
                continue;
            }
            
            try {
                const waypoint = this.parseLine(line, i + 1);
                this.waypoints.push(waypoint);
            } catch (error) {
                throw new Error(`第${i + 1}行解析错误: ${error.message}`);
            }
        }
        
        if (this.waypoints.length === 0) {
            throw new Error('文件中没有有效的路径点数据');
        }
        
        console.log(`成功解析${this.waypoints.length}个路径点`);
        return this.waypoints;
    }
    
    /**
     * 解析单行数据
     * @param {string} line - 行内容
     * @param {number} lineNumber - 行号
     * @returns {Object} 路径点对象
     */
    parseLine(line, lineNumber) {
        const parts = line.split(/[,\s]+/).filter(p => p.trim() !== '');
        
        if (parts.length !== 6) {
            throw new Error(`每行需要6个数值 (x,y,theta,vx,vy,omega)`);
        }
        
        const [x, y, theta, vx, vy, omega] = parts.map(p => {
            const num = parseFloat(p);
            if (isNaN(num)) {
                throw new Error(`无效的数值: ${p}`);
            }
            return num;
        });
        
        // 验证数值范围
        this.validateWaypoint({ x, y, theta, vx, vy, omega });
        
        return {
            x: x,
            y: y,
            theta: theta,
            vx: vx,
            vy: vy,
            omega: omega
        };
    }
    
    /**
     * 验证路径点数据
     * @param {Object} waypoint - 路径点对象
     */
    validateWaypoint(waypoint) {
        // 角度范围验证 (-π 到 π)
        if (waypoint.theta < -Math.PI || waypoint.theta > Math.PI) {
            console.warn(`警告: 航向角 ${waypoint.theta} 超出建议范围 [-π, π]`);
        }
        
        // 速度范围验证（可根据实际需求调整）
        const maxVelocity = 5.0; // 最大速度 5 m/s
        const maxAngularVelocity = 2.0; // 最大角速度 2 rad/s
        
        const totalVelocity = Math.sqrt(waypoint.vx ** 2 + waypoint.vy ** 2);
        if (totalVelocity > maxVelocity) {
            console.warn(`警告: 速度 ${totalVelocity.toFixed(2)} m/s 超出最大值 ${maxVelocity} m/s`);
        }
        
        if (Math.abs(waypoint.omega) > maxAngularVelocity) {
            console.warn(`警告: 角速度 ${waypoint.omega.toFixed(2)} rad/s 超出最大值 ${maxAngularVelocity} rad/s`);
        }
    }
    
    /**
     * 获取解析的路径点
     * @returns {Array} 路径点数组
     */
    getWaypoints() {
        return this.waypoints;
    }
    
    /**
     * 获取路径点数量
     * @returns {number} 路径点数量
     */
    getCount() {
        return this.waypoints.length;
    }
    
    /**
     * 清除解析的路径点
     */
    clear() {
        this.waypoints = [];
    }
}

/**
 * 创建路径解析器实例
 */
export function createPathParser() {
    return new PathParser();
}

/**
 * 生成示例路径文件内容
 * @returns {string} 示例路径文件内容
 */
export function generateSamplePathFile() {
    const sampleWaypoints = [
        // 路径点格式: x, y, theta, vx, vy, omega
        '0.0, 0.0, 0.0, 0.0, 0.0, 0.0',
        '10.0, 5.0, 0.5, 1.0, 0.5, 0.1',
        '20.0, 10.0, 0.3, 1.0, 0.5, -0.05',
        '30.0, 8.0, 0.0, 1.0, 0.0, 0.0',
        '40.0, 5.0, -0.2, 1.0, -0.3, 0.0',
        '50.0, 0.0, 0.0, 0.5, -0.5, 0.0',
        '50.0, -10.0, -0.5, 0.0, -0.5, -0.1',
        '40.0, -15.0, -0.3, -0.5, 0.0, 0.05',
        '30.0, -12.0, 0.0, -0.5, 0.3, 0.0',
        '20.0, -8.0, 0.2, -0.5, 0.4, 0.0',
        '10.0, -5.0, 0.0, -0.5, 0.3, 0.0',
        '0.0, 0.0, 0.0, 0.0, 0.0, 0.0'
    ];
    
    return `# 船舶路径文件
# 格式: x, y, theta, vx, vy, omega
# x, y: 位置坐标 (米)
# theta: 航向角 (弧度)
# vx, vy: 速度分量 (米/秒)
# omega: 角速度 (弧度/秒)

${sampleWaypoints.join('\n')}`;
}