# Architecture Design Document

## System Overview

The Marine Vessel 3-DOF Positioning Control System uses modular architecture, dividing the system into three independent modules: Control Module, Interaction Module, and Simulation Module. Modules communicate through clearly defined interfaces or protocols to achieve decoupled design.

## Architecture Goals

1. **Module Decoupling**: Independent development, testing, and deployment
2. **Clear Interfaces**: Standardized API communication between modules
3. **Easy Extension**: Seamless switch from simulation environment to real hardware
4. **Code Reuse**: Maximize reuse of existing control algorithms

## Module Design

### 1. Control Module

**Design Principle**: Pure logic computation, no hardware dependencies

**Responsibilities**:
- State estimation (ESKF)
- Path tracking
- PID control
- Force allocation
- Unified control API

**Core Components**:
```
ControlEngine (Control Engine)
    ↓
├── ESKF (State Estimation)
├── PathTracker (Path Tracking)
├── TripleDOFPIDController (PID Control)
└── WeightedForceAllocator (Force Allocation)
```

**Interface Definition**:
```python
class ControlEngine:
    def initialize(initial_state: np.ndarray) -> None
    def reset() -> None
    def compute_control(sensor_data: SensorData, target: ControlTarget) -> ControlOutput
    def get_controller_status() -> ControllerStatus
    def update_controller_params(params: Dict) -> None
    def set_mode(mode: ControlMode) -> None
```

**Features**:
- Thread-safe design
- Support for multi-threaded environment calls
- Stateless or minimal internal state
- No hardware I/O or network dependencies

### 2. Interaction Module

**Design Principle**: Gateway mode, only for scheduling and forwarding

**Responsibilities**:
- WebSocket communication (Web UI)
- ModbusTCP communication (simulation/PLC)
- Control loop scheduling (10Hz)
- State push (1Hz)
- Parameter management
- Data persistence
- Safety logic

**Core Components**:
```
InteractionGateway (Main Gateway)
    ↓
├── Control Loop (10Hz)
│   ├── Modbus Client (read sensors)
│   ├── Control API call
│   ├── Modbus Client (write torque)
│   └── Database storage
└── State Pusher (1Hz)
    └── WebSocket Push
```

**Interface Definition**:
```python
class InteractionGateway:
    def start() -> None
    def stop() -> None
    def handle_client_command(command: Dict) -> Optional[Dict]
    def get_system_status() -> Dict
    def update_parameters(params: Dict) -> bool
```

**Thread Model**:
- Control loop thread: 10Hz, high-frequency control
- State push thread: 1Hz, reduced network load
- Main thread: Command routing and scheduling

### 3. Simulation Module

**Design Principle**: Complete physical simulation, independent operation

**Responsibilities**:
- Complete vessel dynamics simulation
- Environmental disturbances (wind, waves, current)
- Sensor data generation
- Sensor noise injection
- ModbusTCP server

**Core Components**:
```
SimulationModbusServer (Modbus Server)
    ↓
Physics Engine
    ↓
├── Vessel Dynamics
├── Environment Disturbance
└── Sensor Simulation
    ├── GPS
    ├── IMU
    ├── Angle Sensors
    └── Encoders
```

**Interface Definition**:
```python
class SimulationModbusServer:
    def start() -> None
    def stop() -> None
    def step() -> None
    def set_initial_state(state: np.ndarray) -> None
    def get_simulation_state() -> Dict
    def reset_simulation() -> None
```

## Data Flow

### Control Loop (10Hz)

```
1. Modbus Client reads registers → SensorData
2. ControlEngine.compute_control(SensorData, Target) → ControlOutput
3. Modbus Client writes registers ← ControlOutput.motor_torques
4. Database stores data
```

### State Push (1Hz)

```
1. ControlEngine.get_controller_status() → ControllerStatus
2. ControlEngine.get_internal_state() → Dict
3. WebSocket Server push → Web client
```

### Client Communication (Event-Driven)

```
Web UI → WebSocket → Command routing → Control loop / Parameter update
Web UI ← WebSocket ← State push ← Simulation data
```

## Communication Protocols

### WebSocket Protocol (JSON Format)

**Client → Server**:
```json
{
  "type": "command",
  "command": "start|stop|set_mode|...",
  "payload": {...}
}
```

**Server → Client**:
```json
{
  "type": "response|status|state|error",
  "data": {...},
  "timestamp": 1234567890.123
}
```

### ModbusTCP Protocol

**Input Registers (Read-Only)**:
- 40001-40006: Vessel state [x, y, θ, vx, vy, ωθ]
- 40007-40014: Raw sensor data
- 40015-40022: Filtered data

**Holding Registers (Read/Write)**:
- 00001-00004: Motor torque [T1, T2, T3, T4]
- 00005: Control mode
- 00006-00008: Target state

## Configuration Management

All system parameters are centralized in `config/` directory using Python classes:

- `vessel_params.py`: Vessel physical parameters
- `sensor_params.py`: Sensor parameters
- `controller_params.py`: Controller parameters
- `communication_params.py`: Communication parameters
- `database_params.py`: Database parameters

## Data Persistence

### SQLite Database

**Table Structure**:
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

**Data Retention Policy**:
- Default 30-day retention
- Automatic backup support
- Configurable maximum file size

## Thread Safety

### Control Module
- All methods designed to be reentrant
- Internal state protected by locks
- Support for multi-threaded concurrent calls

### Interaction Module
- Control loop and state push threads are independent
- Shared data protected by locks
- Deadlock-avoidance design

### Simulation Module
- Simulation engine runs single-threaded
- Modbus register access is thread-safe
- State access uses read-write locks

## Extension Design

### Support for Real Hardware

Simply replace the simulation module with a real PLC:

```python
# Simulation environment
simulation_server = SimulationModbusServer(config, port=10502)

# Real hardware
modbus_client = ModbusTCPClient(host='192.168.1.100', port=10502)
```

### Control Algorithm Extension

Implement new controller class and integrate into `ControlEngine`:

```python
class NewController:
    def update(self, state, target) -> np.ndarray:
        # New control algorithm
        pass

# Integrate into control engine
control_engine.add_controller(NewController())
```

## Performance Optimization

### Control Loop (10Hz)
- Minimize lock hold time
- Pre-allocate memory
- Avoid frequent memory allocation/deallocation

### State Push (1Hz)
- Batch process data
- Compress JSON messages
- Use efficient serialization

### Simulation Step (10Hz)
- Use NumPy vectorized computation
- Avoid Python loops
- Cache computation results

## Testing Strategy

### Unit Tests
- Control module: Test each control algorithm
- Interaction module: Test command routing and parameter management
- Simulation module: Test physics engine and sensor simulation

### Integration Tests
- Control loop end-to-end test
- WebSocket communication test
- ModbusTCP communication test

### Performance Tests
- Control loop frequency test
- State push latency test
- Simulation step time test

## Fault Handling

### Communication Disconnection
- WebSocket: Auto-reconnect mechanism
- ModbusTCP: Timeout retry
- Timeout protection: Stop control output

### Data Anomaly
- Sensor data validation
- Control output limiting
- Abnormal state alarm

### System Recovery
- Independent module restart
- State persistence
- Parameter recovery mechanism

## Future Extensions

1. **MPC Control**: Add model predictive controller
2. **Adaptive Control**: Implement parameter adaptive adjustment
3. **Multi-Vessel Coordination**: Support multi-vessel coordinated positioning
4. **Cloud Monitoring**: Implement remote monitoring and data analysis
5. **Machine Learning**: Introduce reinforcement learning for control strategy optimization