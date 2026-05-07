# 架构设计文档

## 系统概述

海洋船舶3-DOF定位控制系统采用模块化架构设计，将系统划分为三个独立的模块：控制模块、交互模块和仿真模块。各模块通过明确定义的接口或协议通信，实现解耦设计。

## 架构目标

1. **模块解耦**: 各模块独立开发、测试和部署
2. **接口清晰**: 通过标准化的API实现模块间通信
3. **易于扩展**: 支持仿真环境到实际硬件的无缝切换
4. **代码复用**: 最大化复用现有控制算法

## 模块设计

### 1. 控制模块 (Control Module)

**设计原则**: 纯逻辑计算，无硬件依赖

**职责**:
- 状态估计 (ESKF)
- 路径追踪
- PID控制
- 力分配
- 提供统一控制API

**核心组件**:
```
ControlAPI (对外接口)
    ↓
ControllerEngine (控制引擎)
    ↓
├── ESKF (状态估计)
├── PathTracker (路径追踪)
├── TripleDOFPIDController (PID控制)
└── WeightedForceAllocator (力分配)
```

**接口定义**:
```python
class ControlAPI:
    def initialize(initial_state: np.ndarray) -> None
    def reset() -> None
    def compute_control(sensor_data: SensorData, target: ControlTarget) -> ControlOutput
    def get_controller_status() -> ControllerStatus
    def update_controller_params(params: Dict) -> None
    def set_mode(mode: ControlMode) -> None
```

**特性**:
- 线程安全设计
- 支持多线程环境调用
- 无状态或仅维护最小内部状态
- 不依赖硬件IO或网络通信

### 2. 交互模块 (Interaction Module)

**设计原则**: 网关模式，仅做调度和转发

**职责**:
- WebSocket通信 (Web UI)
- ModbusTCP通信 (仿真/PLC)
- 控制循环调度 (10Hz)
- 状态推送 (1Hz)
- 参数管理
- 数据持久化
- 安全逻辑

**核心组件**:
```
InteractionGateway (主网关)
    ↓
├── Control Loop (10Hz)
│   ├── Modbus Client (读传感器)
│   ├── Control API调用
│   ├── Modbus Client (写扭矩)
│   └── 数据库存储
└── State Pusher (1Hz)
    └── WebSocket推送
```

**接口定义**:
```python
class InteractionGateway:
    def start() -> None
    def stop() -> None
    def handle_client_command(command: Dict) -> Optional[Dict]
    def get_system_status() -> Dict
    def update_parameters(params: Dict) -> bool
```

**线程模型**:
- 控制循环线程: 10Hz，高频率控制
- 状态推送线程: 1Hz，降低网络负载
- 主线程: 指令路由和调度

### 3. 仿真模块 (Simulation Module)

**设计原则**: 完整物理仿真，独立运行

**职责**:
- 完整船体动力学仿真
- 环境扰动 (风、浪、流)
- 传感器数据生成
- 传感器噪声注入
- ModbusTCP服务器

**核心组件**:
```
SimulationModbusServer (Modbus服务器)
    ↓
Physics Engine (物理引擎)
    ↓
├── Vessel Dynamics (船体动力学)
├── Environment Disturbance (环境扰动)
└── Sensor Simulation (传感器仿真)
    ├── GPS
    ├── IMU
    ├── Angle Sensors
    └── Encoders
```

**接口定义**:
```python
class SimulationModbusServer:
    def start() -> None
    def stop() -> None
    def step() -> None
    def set_initial_state(state: np.ndarray) -> None
    def get_simulation_state() -> Dict
    def reset_simulation() -> None
```

## 数据流向

### 控制循环 (10Hz)

```
1. Modbus Client读取寄存器 → SensorData
2. ControlAPI.compute_control(SensorData, Target) → ControlOutput
3. Modbus Client写入寄存器 ← ControlOutput.motor_torques
4. 数据库存储数据
```

### 状态推送 (1Hz)

```
1. ControlAPI.get_controller_status() → ControllerStatus
2. ControlAPI.get_internal_state() → Dict
3. WebSocket Server推送 → Web客户端
```

### 客户端通信 (事件驱动)

```
Web UI → WebSocket → 指令路由 → 控制循环/参数更新
Web UI ← WebSocket ← 状态推送 ← 仿真数据
```

## 通信协议

### WebSocket协议 (JSON格式)

**客户端 → 服务器**:
```json
{
  "type": "command",
  "command": "start|stop|set_mode|...",
  "payload": {...}
}
```

**服务器 → 客户端**:
```json
{
  "type": "response|status|state|error",
  "data": {...},
  "timestamp": 1234567890.123
}
```

### ModbusTCP协议

**输入寄存器 (只读)**:
- 40001-40006: 船体状态 [x, y, θ, vx, vy, ωθ]
- 40007-40014: 传感器原始数据
- 40015-40022: 滤波后数据

**保持寄存器 (读写)**:
- 00001-00004: 电机扭矩 [T1, T2, T3, T4]
- 00005: 控制模式
- 00006-00008: 目标状态

## 配置管理

所有系统参数集中在`config/`目录中，使用Python类管理:

- `vessel_params.py`: 船体物理参数
- `sensor_params.py`: 传感器参数
- `controller_params.py`: 控制器参数
- `communication_params.py`: 通信参数
- `database_params.py`: 数据库参数

## 数据持久化

### SQLite数据库

**表结构**:
```sql
CREATE TABLE sensor_data (
    timestamp REAL,
    gps_x REAL,
    gps_y REAL,
    gps_theta REAL,
    imu_accel_x REAL,
    imu_accel_y REAL,
    imu_omega REAL,
    angles TEXT,
    rope_lengths TEXT
);

CREATE TABLE control_output (
    timestamp REAL,
    motor_torques TEXT,
    estimated_state TEXT,
    rope_tensions TEXT
);
```

**数据保留策略**:
- 默认保留30天
- 支持自动备份
- 可配置最大文件大小

## 线程安全

### 控制模块
- 所有方法设计为可重入
- 内部状态使用锁保护
- 支持多线程并发调用

### 交互模块
- 控制循环和状态推送线程独立
- 共享数据使用锁保护
- 避免死锁设计

### 仿真模块
- 仿真引擎单线程运行
- Modbus寄存器访问线程安全
- 状态获取使用读写锁

## 扩展性设计

### 支持真实硬件

通过替换仿真模块为真实PLC即可实现实际运行:

```python
# 仿真环境
simulation_server = SimulationModbusServer(config, port=10502)

# 真实硬件
modbus_client = ModbusTCPClient(host='192.168.1.100', port=10502)
```

### 控制算法扩展

通过实现新的控制器类并集成到`ControllerEngine`中:

```python
class NewController:
    def update(self, state, target) -> np.ndarray:
        # 新控制算法
        pass

# 集成到控制引擎
controller_engine.add_controller(NewController())
```

## 性能优化

### 控制循环 (10Hz)
- 最小化锁持有时间
- 预分配内存
- 避免频繁的内存分配/释放

### 状态推送 (1Hz)
- 批量处理数据
- 压缩JSON消息
- 使用高效序列化

### 仿真步进 (10Hz)
- 使用NumPy向量化计算
- 避免Python循环
- 缓存计算结果

## 测试策略

### 单元测试
- 控制模块: 测试各个控制算法
- 交互模块: 测试指令路由和参数管理
- 仿真模块: 测试物理引擎和传感器仿真

### 集成测试
- 控制循环端到端测试
- WebSocket通信测试
- ModbusTCP通信测试

### 性能测试
- 控制循环频率测试
- 状态推送延迟测试
- 仿真步进时间测试

## 故障处理

### 通信断连
- WebSocket: 自动重连机制
- ModbusTCP: 超时重试
- 超时保护: 停止控制输出

### 数据异常
- 传感器数据校验
- 控制输出限幅
- 异常状态报警

### 系统恢复
- 模块独立重启
- 状态持久化
- 参数恢复机制

## 未来扩展

1. **MPC控制**: 添加模型预测控制器
2. **自适应控制**: 实现参数自适应调整
3. **多船协同**: 支持多船协同定位
4. **云端监控**: 实现远程监控和数据分析
5. **机器学习**: 引入强化学习优化控制策略
