/**
 * 路径文件解析器
 * 解析路径点文件并验证数据
 */

export class PathParser {
    constructor() {
        this.requiredFields = ['x', 'y', 'theta', 'v'];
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
                    console.log(`文件内容长度: ${content.length}`);
                    console.log(`文件内容前100字符: "${content.substring(0, 100)}"`);
                    const waypoints = this.parseContent(content);
                    resolve(waypoints);
                } catch (error) {
                    console.error('解析失败:', error);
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

            // 跳过空行、注释行和表头行
            if (!line || line.startsWith('#') || line.startsWith('//')) {
                continue;
            }
            // 跳过纯表头行 (x,y,theta,v 或类似格式)
            if (line.match(/^[xytheta,\s]+$/i)) {
                console.log(`跳过表头行 ${i + 1}: "${line}"`);
                continue;
            }

            try {
                const waypoint = this.parseLine(line, i + 1);
                this.waypoints.push(waypoint);
            } catch (error) {
                console.error(`解析第${i + 1}行失败: "${line}"`, error);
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

        console.log(`解析第${lineNumber}行: "${line}" -> ${parts.length}个部分: ${JSON.stringify(parts)}`);

        if (parts.length !== 4) {
            throw new Error(`第${lineNumber}行: 需要4个数值(x,y,theta,v)，实际${parts.length}个: "${line}"`);
        }

        const values = parts.map((p, idx) => {
            const trimmed = p.trim();
            const num = parseFloat(trimmed);
            if (isNaN(num)) {
                throw new Error(`第${lineNumber}行: 第${idx + 1}个值 "${trimmed}" 无法解析为数字`);
            }
            return num;
        });

        const [x, y, theta, v] = values;

        this.validateWaypoint({ x, y, theta, v });

        return { x, y, theta, v };
    }
    
    /**
     * 验证路径点数据
     * @param {Object} waypoint - 路径点对象
     */
    validateWaypoint(waypoint) {
        if (waypoint.theta < -Math.PI || waypoint.theta > Math.PI) {
            console.warn(`警告: 航向角 ${waypoint.theta} 超出建议范围 [-π, π]`);
        }

        const maxVelocity = 5.0;
        if (waypoint.v > maxVelocity) {
            console.warn(`警告: 速度 ${waypoint.v.toFixed(2)} m/s 超出最大值 ${maxVelocity} m/s`);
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
        '0.0, 0.0, 0.0, 0.5',
        '10.0, 0.0, 0.0, 0.5',
        '20.0, 0.0, 0.0, 0.5',
        '20.0, 10.0, 1.57, 0.5',
        '20.0, 20.0, 1.57, 0.5',
        '10.0, 20.0, 3.14, 0.5',
        '0.0, 20.0, 3.14, 0.5',
        '0.0, 10.0, -1.57, 0.5',
        '0.0, 0.0, -1.57, 0.5'
    ];

    return `# 船舶路径文件
# 格式: x, y, theta, v
# x, y: 位置坐标 (米)
# theta: 航向角 (弧度)
# v: 目标速度 (米/秒)

${sampleWaypoints.join('\n')}`;
}