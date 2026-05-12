# API Reference Document

## Control Module API

### ControlEngine

The unified external interface of the control module, providing vessel positioning control functionality.

#### Initialization

```python
from control.core.control_engine import ControlEngine

control_engine = ControlEngine(config)
```

**Parameters**:
- `config` (Dict): Controller configuration dictionary

#### Methods

##### initialize()

Initialize controller state.

```python
control_engine.initialize(initial_state)
```

**Parameters**:
- `initial_state` (np.ndarray): Initial state [x, y, theta, vx, vy, omega]

##### compute_control()

Compute control output (core interface).

```python
control_output = control_engine.compute_control(sensor_data, control_target)
```

**Parameters**:
- `sensor_data` (SensorData): Raw sensor data
- `control_target` (ControlTarget): Control target (auto/manual)

**Returns**:
- `ControlOutput`: Control output object

##### get_controller_status()

Get controller status.

```python
status = control_engine.get_controller_status()
```

**Returns**:
- `ControllerStatus`: Controller status object

##### update_controller_params()

Online update controller parameters.

```python
control_engine.update_controller_params(params)
```

**Parameters**:
- `params` (Dict): Parameter dictionary, e.g., {'pid_x_kp': 6000.0}

##### set_mode()

Set control mode.

```python
control_engine.set_mode(ControlMode.AUTO)
```

**Parameters**:
- `mode` (ControlMode): Control mode (MANUAL/AUTO)

##### load_path()

Load waypoint sequence.

```python
control_engine.load_path(waypoints)
```

**Parameters**:
- `waypoints` (List[PathWaypoint]): Waypoint list

### PathTracker

Path tracking algorithm that computes desired velocity and heading based on current position and waypoint sequence.

#### Initialization

```python
from control.core.path_tracker import PathTracker

tracker = PathTracker(lookahead_distance=2.0)
```

**Parameters**:
- `lookahead_distance` (float): Lookahead distance [m]

#### Methods

##### set_path()

Set waypoint sequence.

```python
tracker.set_path(waypoints)
```

**Parameters**:
- `waypoints` (List[PathWaypoint]): Waypoint list

##### compute_target()

Compute current target.

```python
target = tracker.compute_target(current_state, target_velocity)
```

**Parameters**:
- `current_state` (np.ndarray): Current state [x, y, theta, vx, vy, omega]
- `target_velocity` (float): Target translation velocity [m/s]

**Returns**:
- `PathTrackingOutput`: Tracking output

## Interaction Module API

### InteractionGateway

Main gateway of the interaction server, responsible for command routing and scheduling.

#### Initialization

```python
from interaction.server.gateway import InteractionGateway
from config import communication_params

gateway = InteractionGateway(communication_params.__dict__)
```

**Parameters**:
- `config` (Dict): Gateway configuration dictionary

#### Methods

##### start()

Start gateway.

```python
gateway.start()
```

##### stop()

Stop gateway.

```python
gateway.stop()
```

##### handle_client_command()

Handle client command.

```python
response = gateway.handle_client_command(command)
```

**Parameters**:
- `command` (Dict): Client command

**Returns**:
- `Dict`: Response message (optional)

##### get_system_status()

Get system status.

```python
status = gateway.get_system_status()
```

**Returns**:
- `Dict`: System status dictionary

##### update_parameters()

Online update parameters.

```python
success = gateway.update_parameters(params)
```

**Parameters**:
- `params` (Dict): Parameter dictionary

**Returns**:
- `bool`: Success status

## Simulation Module API

### SimulationModbusServer

Simulation ModbusTCP server providing physical environment simulation.

#### Initialization

```python
from simulation.modbus_server import SimulationModbusServer, SimulationConfig

config = SimulationConfig()
server = SimulationModbusServer(config, port=10502)
```

**Parameters**:
- `config` (SimulationConfig): Simulation configuration
- `port` (int): ModbusTCP port

#### Methods

##### start()

Start simulation server.

```python
server.start()
```

##### stop()

Stop simulation server.

```python
server.stop()
```

##### step()

Execute single simulation step.

```python
server.step()
```

##### set_initial_state()

Set initial state.

```python
server.set_initial_state(state)
```

**Parameters**:
- `state` (np.ndarray): Initial state [x, y, theta, vx, vy, omega]

##### get_simulation_state()

Get simulation state.

```python
state = server.get_simulation_state()
```

**Returns**:
- `Dict`: Simulation state dictionary

##### reset_simulation()

Reset simulation.

```python
server.reset_simulation()
```

##### write_motor_torques()

Write motor torques (simulated).

```python
server.write_motor_torques(torques)
```

**Parameters**:
- `torques` (np.ndarray): Motor torque array [T1, T2, T3, T4]

## Data Structures

### SensorData

Sensor data structure.

```python
@dataclass
class SensorData:
    gps_x: float              # GPS X coordinate [m]
    gps_y: float              # GPS Y coordinate [m]
    gps_theta: float          # GPS heading [rad]
    imu_accel_x: float        # IMU X acceleration [m/s²]
    imu_accel_y: float        # IMU Y acceleration [m/s²]
    imu_omega: float          # IMU angular velocity [rad/s]
    angles: np.ndarray        # Angle sensor data (8 sensors)
    rope_lengths: np.ndarray  # Encoder data (4 sensors)
    timestamp: float          # Timestamp [s]
```

### ControlTarget

Control target data structure.

```python
@dataclass
class ControlTarget:
    mode: ControlMode                          # Control mode
    path_waypoints: Optional[List[PathWaypoint]]  # Waypoint list
    target_velocity: Optional[float]          # Target translation velocity [m/s]
    manual_velocity_cmd: Optional[np.ndarray] # Manual velocity command [vx, vy]
    manual_heading_cmd: Optional[float]        # Manual heading command [omega]
```

### ControlOutput

Control output data structure.

```python
@dataclass
class ControlOutput:
    motor_torques: np.ndarray     # Motor torques [N·m]
    estimated_state: np.ndarray   # Estimated state
    error_covariance: np.ndarray  # Error covariance
    rope_tensions: np.ndarray     # Rope tensions [N]
    timestamp: float              # Timestamp [s]
```

### PathWaypoint

Waypoint data structure.

```python
@dataclass
class PathWaypoint:
    x: float        # X coordinate [m]
    y: float        # Y coordinate [m]
    theta: float    # Heading [rad]
    vx: float = 0.0  # X velocity [m/s]
    vy: float = 0.0  # Y velocity [m/s]
    omega: float = 0.0  # Angular velocity [rad/s]
```

### ControllerStatus

Controller status.

```python
@dataclass
class ControllerStatus:
    is_running: bool               # Running status
    current_mode: ControlMode      # Current mode
    position_error: float          # Position error [m]
    heading_error: float           # Heading error [rad]
    control_output_magnitude: float  # Control output magnitude [N]
```

## Communication Protocols

### WebSocket Protocol

#### Client → Server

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

**Command Types**:
- `start`: Start system
- `stop`: Stop system
- `set_mode`: Set mode (MANUAL/AUTO)
- `set_target_velocity`: Set target velocity
- `load_path`: Load path
- `manual_control`: Manual control
- `update_params`: Update parameters
- `get_status`: Get status

#### Server → Client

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

**Message Types**:
- `response`: Response to client command
- `status`: System status
- `state`: System state data
- `error`: Error message
- `info`: Information message

### ModbusTCP Protocol

#### Input Registers (Read-Only, 40001-49999)

| Register | Data Type | Description |
|----------|-----------|-------------|
| 40001-40006 | float32 | Vessel state [x, y, theta, vx, vy, omega] |
| 40007-40014 | float32 | Raw sensor data |
| 40015-40022 | float32 | Filtered data |

#### Holding Registers (Read/Write, 00001-09999)

| Register | Data Type | Description |
|----------|-----------|-------------|
| 00001-00004 | float32 | Motor torques [T1, T2, T3, T4] |
| 00005 | uint16 | Control mode |
| 00006-00008 | float32 | Target state |

## Example Code

### Control Module Usage Example

```python
import numpy as np
from control.core.control_engine import ControlEngine
from common.utils.data_structs import ControlMode, SensorData, PathWaypoint, ControlTarget

# Initialize control API
control_engine = ControlEngine({})
initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
control_engine.initialize(initial_state)

# Create sensor data
sensor_data = SensorData(
    gps_x=0.0, gps_y=0.0, gps_theta=0.0,
    imu_accel_x=0.0, imu_accel_y=0.0, imu_omega=0.0,
    angles=np.zeros(8), rope_lengths=np.array([100.0, 100.0, 100.0, 100.0]),
    timestamp=0.0
)

# Create control target
waypoints = [PathWaypoint(x=10.0, y=0.0, theta=0.0)]
control_target = ControlTarget(
    mode=ControlMode.AUTO,
    path_waypoints=waypoints,
    target_velocity=0.5
)

# Compute control output
control_output = control_engine.compute_control(sensor_data, control_target)
print(f"Motor torques: {control_output.motor_torques}")
```

### Interaction Module Usage Example

```python
from interaction.server.gateway import InteractionGateway
from config import communication_params

# Initialize gateway
gateway = InteractionGateway(communication_params.__dict__)

# Handle client command
command = {
    "type": "command",
    "command": "start",
    "payload": {}
}
response = gateway.handle_client_command(command)

# Get system status
status = gateway.get_system_status()
print(f"System status: {status}")
```

### Simulation Module Usage Example

```python
from simulation.modbus_server import SimulationModbusServer, SimulationConfig
import numpy as np

# Initialize simulation server
config = SimulationConfig()
server = SimulationModbusServer(config, port=10502)

# Set initial state
initial_state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
server.set_initial_state(initial_state)

# Run simulation
for i in range(10):
    server.step()
    state = server.get_simulation_state()
    print(f"Step {i+1}: {state['vessel_state']}")
```