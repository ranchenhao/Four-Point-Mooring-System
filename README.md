# 海洋船舶3-DOF定位控制系统

基于Python的海洋船舶三自由度定位控制系统，采用模块化架构设计，支持仿真和实际硬件运行。

## 系统架构

系统由三个独立模块组成：

### 1. 控制模块 (Control Module)
纯逻辑计算模块，提供定位控制算法，不依赖硬件IO或网络通信。

**核心功能：**
- 状态估计 (ESKF误差状态卡尔曼滤波器)
- 路径追踪算法
- PID三自由度控制器
- 力分配算法
- 角度传感器滤波

### 2. 交互模块 (Interaction Module)
网关和调度模块，负责通信、参数管理和安全逻辑。

**核心功能：**
- WebSocket服务器 (Web UI通信)
- ModbusTCP客户端 (与仿真/PLC通信)
- 双线程控制循环 (10Hz控制 + 1Hz状态推送)
- 时序数据库 (SQLite数据存储)
- 参数在线调整

### 3. 仿真模块 (Simulation Module)
物理环境仿真模块，提供完整的动力学模型和传感器仿真。

**核心功能：**
- 完整船体动力学仿真
- 环境扰动 (风、浪、流)
- 传感器数据生成 (GPS、IMU、角度、编码器)
- 传感器噪声注入
- ModbusTCP服务器接口

## 快速开始

### 安装依赖

```bash
pip install numpy scipy matplotlib websockets pymodbus flask
```

### 启动系统

#### Windows/WSL环境 (推荐)

1. **一键启动** (最简单):
   ```
   双击运行: scripts\quick_start.bat
   ```
   或者在命令提示符中:
   ```cmd
   scripts\quick_start.bat
   ```

2. **详细启动** (带日志):
   ```cmd
   scripts\start_server.bat
   ```

3. **停止服务**:
   ```cmd
   scripts\stop_server.bat
   ```

4. **网络诊断** (如果遇到连接问题):
   ```cmd
   scripts\diagnose_network.bat
   ```

启动后，在Windows浏览器中访问: `http://localhost:8000`

#### Linux/WSL环境

1. **一键启动**:
   ```bash
   bash scripts/start_server.sh
   ```

2. **停止服务**:
   ```bash
   # 按 Ctrl+C 或运行
   pkill -f "start_server.sh"
   ```

3. **网络诊断**:
   ```bash
   bash scripts/diagnose_network.sh
   ```

启动后，在浏览器中访问: `http://localhost:8000`

#### 手动启动 (逐模块)

**1. 启动仿真服务器:**

```bash
cd simulation
python main.py
```

仿真服务器将在ModbusTCP端口10502上运行。

**2. 启动交互服务器:**

```bash
cd interaction/server
python main.py
```

交互服务器将在以下地址运行：
- WebSocket服务器: `ws://localhost:8765`
- Web UI HTTP服务器: `http://localhost:8000`

**3. 访问Web界面:**

```bash
cd interaction/client
python -m http.server 8000
```

然后在浏览器中访问: `http://localhost:8000`

### 测试控制模块

```bash
cd control
python -m pytest tests/
```

## 系统使用

### 自动模式

1. 在Web UI中切换到"自动"模式
2. 上传路径文件 (JSON格式)
3. 设置目标平移速度
4. 点击"启动"按钮

### 手动模式

1. 在Web UI中切换到"手动"模式
2. 使用二轴摇杆控制平移速度
3. 使用单轴摇杆控制朝向
4. 点击"启动"按钮

## 路径文件格式

```json
{
  "waypoints": [
    {
      "x": 10.0,
      "y": 0.0,
      "theta": 0.0,
      "vx": 0.5,
      "vy": 0.0,
      "omega": 0.0
    },
    {
      "x": 10.0,
      "y": 10.0,
      "theta": 1.57,
      "vx": 0.0,
      "vy": 0.5,
      "omega": 0.0
    }
  ]
}
```

## 数据存储

传感器原始数据和控制输出将自动保存到SQLite数据库：
- 数据库位置: `data/supply_platform.db`
- 数据保留期: 30天 (可配置)

## 配置说明

所有系统参数集中在`config/`目录中：

- `vessel_params.py`: 船体物理参数
- `sensor_params.py`: 传感器参数
- `controller_params.py`: 控制器参数
- `communication_params.py`: 通信参数
- `database_params.py`: 数据库参数

## 项目结构

```
supply_platform/
├── control/                    # 控制模块
│   ├── core/                   # 核心算法
│   ├── estimation/             # 状态估计
│   ├── dynamics/               # 动力学模型
│   ├── utils/                  # 工具函数
│   └── interface/              # 对外接口
├── interaction/                # 交互模块
│   ├── server/                 # 服务器
│   │   ├── communication/      # 通信模块
│   │   └── database/           # 数据库
│   └── client/                 # Web客户端
├── simulation/                 # 仿真模块
│   ├── dynamics/               # 完整动力学
│   ├── sensors/                # 传感器仿真
│   ├── environment/            # 环境扰动
│   └── modbus_server.py        # Modbus服务器
└── config/                     # 配置管理
```

## 技术栈

- **数值计算**: NumPy, SciPy
- **网络通信**: WebSockets, ModbusTCP
- **Web服务**: Flask
- **数据存储**: SQLite
- **可视化**: Matplotlib

## 架构原则

### 控制模块
- 纯逻辑计算，无IO依赖
- 线程安全API设计
- 最小化内部状态

### 交互模块
- 网关模式，仅做调度
- 双线程模型 (控制循环 + 状态推送)
- 参数管理和安全逻辑

### 仿真模块
- 完整物理动力学
- ModbusTCP服务器接口
- 传感器噪声注入
- 独立运行

## 文档

- [AGENTS.md](AGENTS.md) - 开发者指南
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) - 架构设计文档
- [docs/API_REFERENCE.md](docs/API_REFERENCE.md) - API参考文档

## 许可证

本项目采用MIT许可证。

## 贡献

欢迎提交Issue和Pull Request！
