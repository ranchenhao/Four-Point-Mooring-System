# AGENTS.md

## Project Overview
Python-based marine simulation system for vessel 3-DOF positioning control simulation. Refactored into three independent modules: Control, Interaction, and Simulation.

## Essential Commands

### Module Execution
```bash
# Start Interaction Server (Gateway)
cd interaction/server
python main.py                 # Start WebSocket + ModbusTCP gateway

# Start Simulation Server
cd simulation
python main.py                 # Start ModbusTCP simulation server

# Run Control Tests
cd control
python -m pytest tests/        # Run control module tests
```

### Setup & Dependencies
```bash
pip install numpy scipy matplotlib websockets pymodbus flask
```

### Results Viewing
- Interaction Server: http://localhost:8765 (Web UI)
- Simulation Server: ModbusTCP port 10502
- Data Storage: SQLite database in data/supply_platform.db

## Critical Project Structure

### Control Module (`control/`)
```
control/
├── core/                     # Core control algorithms
│   ├── pid_controller.py     # PID controller
│   ├── force_allocator.py    # Force allocation
│   ├── path_tracker.py       # Path tracking logic (NEW)
│   └── controller_engine.py  # Controller engine
├── dynamics/                 # Dynamics for control
│   └── rope_model.py         # Rope tension model
├── estimation/               # State estimation
│   ├── eskf.py              # Error-state Kalman filter
│   └── angle_filter.py      # Angle sensor filtering
├── utils/                    # Common utilities
│   ├── rotation.py          # Rotation math
│   └── data_structs.py      # Data structures
└── interface/                # External interface
    └── control_api.py       # Unified control API
```

### Interaction Module (`interaction/`)
```
interaction/
├── server/                   # Interaction server
│   ├── main.py              # Server entry point
│   ├── gateway.py           # Main gateway
│   ├── command_router.py    # Command routing
│   ├── parameter_manager.py # Parameter management
│   ├── control_loop.py      # Control loop thread
│   ├── state_pusher.py      # State push thread
│   ├── communication/       # Communication modules
│   │   ├── websocket_server.py
│   │   ├── modbus_client.py
│   │   └── protocol.py
│   └── database/            # Data storage
│       └── time_series_db.py
└── client/                  # Web client
    ├── static/             # Static resources
    ├── templates/          # HTML templates
    └── js/                 # Frontend JavaScript
```

### Simulation Module (`simulation/`)
```
simulation/
├── main.py                  # Simulation server entry point
├── physics_engine.py        # Physics engine
├── dynamics/               # Complete dynamics
│   ├── vessel_dynamics.py  # Vessel dynamics
│   └── rope_model.py       # Rope model
├── sensors/                # Sensor simulation
│   ├── gps_sim.py         # GPS simulation
│   ├── imu_sim.py         # IMU simulation
│   ├── angle_sensor_sim.py # Angle sensor simulation
│   └── encoder_sim.py     # Encoder simulation
├── environment/            # Environment disturbance
│   └── disturbance.py     # Wind, wave, current
└── modbus_server.py        # ModbusTCP server
```

### Config Module (`config/`)
```
config/
├── vessel_params.py        # Vessel parameters
├── sensor_params.py        # Sensor parameters
├── controller_params.py    # Controller parameters
├── communication_params.py # Communication parameters (NEW)
└── database_params.py      # Database parameters (NEW)
```

## Key Configuration

### Centralized Parameters
- All parameters in `config/` module using parameter classes
- Key classes: `VesselParams`, `SensorParams`, `ControllerParams`, `CommunicationParams`

### Simulation Parameters
- Control loop: 10Hz
- State push: 1Hz
- Simulation dt: 0.1s
- Initial state: [0,0,0,0,0,0] position/velocity

## Important Conventions

### Data Structure
- State vector: [x, y, θ, vx, vy, ωθ] (position, velocity, angular velocity)
- Sensor data: GPS, IMU, angle sensors, encoders
- Control output: 4 motor torques

### Module Integration
- Control: Pure logic, no I/O dependencies
- Interaction: Gateway pattern, communication and scheduling only
- Simulation: Physics engine with ModbusTCP server

### Communication Protocol
- WebSocket: Client ↔ Interaction Server (JSON)
- ModbusTCP: Interaction Server ↔ Simulation Server (or real PLC)

## Common Pitfalls

### Module Dependencies
- Control module must not depend on hardware I/O
- Interaction server must not implement control logic
- Simulation server must be independent

### Thread Safety
- Control API is designed for multi-threaded access
- Gateway uses separate threads for control loop and state push

### Data Persistence
- SQLite database stores raw sensor data and control output
- Data retention: 30 days default

## File Naming
- Configuration: `{module}_params.py`
- API interfaces: `{module}_api.py`
- Protocol definitions: `protocol.py`
- Database: `supply_platform.db`

## Dependencies
- numpy: Numerical computations
- scipy: Integration and optimization
- websockets: WebSocket communication
- pymodbus: ModbusTCP communication
- flask: Web server (optional)
- No external control libraries - PID and ESKF implemented from scratch

## Architecture Principles

### Control Module
- Pure logic computation
- Stateless or maintains minimal internal state
- Thread-safe API
- No hardware/network dependencies

### Interaction Module
- Gateway pattern only
- No control logic implementation
- Dual-thread model (control loop + state push)
- Parameter management and safety logic

### Simulation Module
- Complete physics dynamics
- ModbusTCP server interface
- Sensor noise injection
- Independent operation
