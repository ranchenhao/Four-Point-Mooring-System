# API参考文档

## 控制模块 API

### ControlEngine

控制模块的统一对外接口，提供船舶定位控制功能。

#### 初始化

```python
from control.core.control_engine import ControlEngine

control_engine = ControlEngine(config)
```

**参数**:
- `config` (Dict): 控制器配置字典

#### 方法

##### initialize()

初始化控制器状态。

```python
control_engine.initialize(initial_state)
```

**参数**:
- `initial_state` (np.ndarray): 初始状态 [x, y, theta, vx, vy, omega]

##### compute_control()

计算控制输出（核心接口）。

```python
control_output = control_engine.compute_control(sensor_data, control_target)
```

**参数**:
- `sensor_data` (SensorData): 传感器原始数据
- `control_target` (ControlTarget): 控制目标（自动/手动）

**返回**:
- `ControlOutput`: 控制输出对象

##### get_controller_status()

获取控制器状态。

```python
status = control_engine.get_controller_status()
```

**返回**:
- `ControllerStatus`: 控制器状态对象

##### update_controller_params()

在线更新控制器参数。

```python
control_engine.update_controller_params(params)
```

**参数**:
- `params` (Dict): 参数字典，如 {'pid_x_kp': 6000.0}

##### set_mode()

设置控制模式。

```python
control_engine.set_mode(ControlMode.AUTO)
```

**参数**:
- `mode` (ControlMode): 控制模式（MANUAL/AUTO）

##### load_path()

加载路径点序列。

```python
control_engine.load_path(waypoints)
```

**参数**:
- `waypoints` (List[PathWaypoint]): 路径点列表

### PathTracker

路径追踪算法，根据当前位置和路径点序列计算期望速度和朝向。

#### 初始化

```python
from control.core.path_tracker import PathTracker

tracker = PathTracker(lookahead_distance=2.0)
```

**参数**:
- `lookahead_distance` (float): 前看距离 [m]

#### 方法

##### set_path()

设置路径点序列。

```python
tracker.set_path(waypoints)
```

**参数**:
- `waypoints` (List[PathWaypoint]): 路径点列表

##### compute_target()

计算当前目标。

```python
target = tracker.compute_target(current_state, target_velocity)
```

**参数**:
- `current_state` (np.ndarray): 当前状态 [x, y, theta, vx, vy, omega]
- `target_velocity` (float): 目标平移速度 [m/s]

**返回**:
- `PathTrackingOutput`: 追踪输出

## 交互模块 API

### InteractionGateway

交互服务器主网关，负责指令路由与调度。

#### 初始化

```python
from interaction.server.gateway import InteractionGateway
from config import communication_params

gateway = InteractionGateway(communication_params.__dict__)
```

**参数**:
- `config` (Dict): 网关配置字典

#### 方法

##### start()

启动网关。

```python
gateway.start()
```

##### stop()

停止网关。

```python
gateway.stop()
```

##### handle_client_command()

处理客户端指令。

```python
response = gateway.handle_client_command(command)
```

**参数**:
- `command` (Dict): 客户端指令

**返回**:
- `Dict`: 响应消息（可选）

##### get_system_status()

获取系统状态。

```python
status = gateway.get_system_status()
```

**返回**:
- `Dict`: 系统状态字典

##### update_parameters()

在线更新参数。

```python
success = gateway.update_parameters(params)
```

**参数**:
- `params` (Dict): 参数字典

**返回**:
- `bool`: 是否成功

## 仿真模块 API

### SimulationModbusServer

仿真ModbusTCP服务器，提供物理环境仿真。

#### 初始化

```python
from simulation.modbus_server import SimulationModbusServer, SimulationConfig

config = SimulationConfig()
server = SimulationModbusServer(config, port=10502)
```

**参数**:
- `config` (SimulationConfig): 仿真配置
- `port` (int): ModbusTCP端口

#### 方法

##### start()

启动仿真服务器。

```python
server.start()
```

##### stop()

停止仿真服务器。

```python
server.stop()
```

##### step()

执行单步仿真。

```python
server.step()
```

##### set_initial_state()

设置初始状态。

```python
server.set_initial_state(state)
```

**参数**:
- `state` (np.ndarray): 初始状态 [x, y, theta, vx, vy, omega]

##### get_simulation_state()

获取仿真状态。

```python
state = server.get_simulation_state()
```

**返回**:
- `Dict`: 仿真状态字典

##### reset_simulation()

重置仿真。

```python
server.reset_simulation()
```

##### write_motor_torques()

写入电机扭矩（模拟）。

```python
server.write_motor_torques(torques)
```

**参数**:
- `torques` (np.ndarray): 电机扭矩数组 [T1, T2, T3, T4]

## 数据结构

### SensorData

传感器数据结构。

```python
@dataclass
class SensorData:
    gps_x: float              # GPS X坐标 [m]
    gps_y: float              # GPS Y坐标 [m]
    gps_theta: float           # GPS朝向 [rad]
    imu_accel_x: float        # IMU X加速度 [m/s²]
    imu_accel_y: float        # IMU Y加速度 [m/s²]
    imu_omega: float          # IMU角速度 [rad/s]
    angles: np.ndarray        # 角度传感器数据 (8个)
    rope_lengths: np.ndarray  # 编码器数据 (4个)
    timestamp: float         # 时间戳 [s]
```

### ControlTarget

控制目标数据结构。

```python
@dataclass
class ControlTarget:
    mode: ControlMode                        # 控制模式
    path_waypoints: Optional[List[PathWaypoint]]  # 路径点列表
    target_velocity: Optional[float]        # 目标平移速度 [m/s]
    manual_velocity_cmd: Optional[np.ndarray]  # 手动速度命令 [vx, vy]
    manual_heading_cmd: Optional[float]     # 手动朝向命令 [omega]
```

### ControlOutput

控制输出数据结构。

```python
@dataclass
class ControlOutput:
    motor_torques: np.ndarray    # 电机扭矩 [N·m]
    estimated_state: np.ndarray  # 估计状态
    error_covariance: np.ndarray  # 误差协方差
    rope_tensions: np.ndarray    # 绳索张力 [N]
    timestamp: float              # 时间戳 [s]
```

### PathWaypoint

路径点数据结构。

```python
@dataclass
class PathWaypoint:
    x: float        # X坐标 [m]
    y: float        # Y坐标 [m]
    theta: float    # 朝向 [rad]
    vx: float = 0.0  # X速度 [m/s]
    vy: float = 0.0  # Y速度 [m/s]
    omega: float = 0.0  # 角速度 [rad/s]
```

### ControllerStatus

控制器状态。

```python
@dataclass
class ControllerStatus:
    is_running: bool              # 是否运行
    current_mode: ControlMode     # 当前模式
    position_error: float         # 位置误差 [m]
    heading_error: float          # 朝向误差 [rad]
    control_output_magnitude: float  # 控制输出幅值 [N]
```

## 通信协议

### WebSocket协议

#### 客户端 → 服务器

```json
{
  "type": "command",
  "command": "start|stop|set_mode|...",
  "payload": {
    "param1": value1,
    "param2": value2
  }
}
```

**指令类型**:
- `start`: 启动系统
- `stop`: 停止系统
- `set_mode`: 设置模式 (MANUAL/AUTO)
- `set_target_velocity`: 设置目标速度
- `load_path`: 加载路径
- `manual_control`: 手动控制
- `update_params`: 更新参数
- `get_status`: 获取状态

#### 服务器 → 客户端

```json
{
  "type": "response|status|state|error",
  "data": {
    "key1": value1,
    "key2": value2
  },
  "timestamp": 1234567890.123
}
```

**消息类型**:
- `response`: 响应客户端指令
- `status`: 系统状态
- `state`: 系统状态数据
- `error`: 错误信息
- `info`: 信息提示

### ModbusTCP协议

#### 输入寄存器 (只读, 40001-49999)

| 寄存器 | 数据类型 | 描述 |
|--------|---------|------|
| 40001-40006 | float32 | 船体状态 [x, y, theta, vx, vy, omega] |
| 40007-40014 | float32 | 传感器原始数据 |
| 40015-40022 | float32 | 滤波后数据 |

#### 保持寄存器 (读写, 00001-09999)

| 寄存器 | 数据类型 | 描述 |
|--------|---------|------|
| 00001-00004 | float32 | 电机扭矩 [T1, T2, T3, T4] |
| 00005 | uint16 | 控制模式 |
| 00006-00008 | float32 | 目标状态 |

## 示例代码

### 控制模块使用示例

```python
import numpy as np
from control.core.control_engine import ControlEngine
from common.data_structs import ControlMode, SensorData, PathWaypoint, ControlTarget

# 初始化控制API
control_engine = ControlEngine({})
initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
control_engine.initialize(initial_state)

# 创建传感器数据
sensor_data = SensorData(
    gps_x=0.0, gps_y=0.0, gps_theta=0.0,
    imu_accel_x=0.0, imu_accel_y=0.0, imu_omega=0.0,
    angles=np.zeros(8), rope_lengths=np.array([100.0, 100.0, 100.0, 100.0]),
    timestamp=0.0
)

# 创建控制目标
waypoints = [PathWaypoint(x=10.0, y=0.0, theta=0.0)]
control_target = ControlTarget(
    mode=ControlMode.AUTO,
    path_waypoints=waypoints,
    target_velocity=0.5
)

# 计算控制输出
control_output = control_engine.compute_control(sensor_data, control_target)
print(f"电机扭矩: {control_output.motor_torques}")
```

### 交互模块使用示例

```python
from interaction.server.gateway import InteractionGateway
from config import communication_params

# 初始化网关
gateway = InteractionGateway(communication_params.__dict__)

# 处理客户端指令
command = {
    "type": "command",
    "command": "start",
    "payload": {}
}
response = gateway.handle_client_command(command)

# 获取系统状态
status = gateway.get_system_status()
print(f"系统状态: {status}")
```

### 仿真模块使用示例

```python
from simulation.modbus_server import SimulationModbusServer, SimulationConfig
import numpy as np

# 初始化仿真服务器
config = SimulationConfig()
server = SimulationModbusServer(config, port=10502)

# 设置初始状态
initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
server.set_initial_state(initial_state)

# 运行仿真
for i in range(10):
    server.step()
    state = server.get_simulation_state()
    print(f"步进 {i+1}: {state['vessel_state']}")
```
