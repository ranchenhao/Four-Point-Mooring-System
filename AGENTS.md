# AGENTS.md

## Project Overview

Python-based marine vessel 3-DOF positioning control simulation system. The system is designed with three independent modules: Control, Interaction, and Simulation.

## Essential Commands

### Module Execution
```bash
# Start Interaction Server (Gateway)
cd interaction/server && python main.py

# Start Simulation Server
cd simulation && python main.py

# Run Control Tests
cd control && python -m pytest tests/
```

### Setup & Dependencies
```bash
pip install -r requirements.txt
```

### Results Viewing
- Interaction Server: http://localhost:8000 (Web UI)
- WebSocket: ws://localhost:8765
- Simulation Server: ModbusTCP port 10502
- Data Storage: SQLite database in data/supply_platform.db

## Critical Project Structure

```
supply_platform/
├── common/                      # Shared utilities
│   ├── dynamics/              # Dynamics models
│   │   ├── rope_model.py      # Rope tension model
│   │   └── vessel_model.py    # Vessel dynamics model
│   └── utils/                 # Common utilities
│       ├── data_structs.py    # Data structures
│       ├── rotation.py        # Rotation math
│       ├── csv_logger.py      # CSV logging
│       └── system_logger.py   # System logging
├── config/                     # Configuration
│   ├── vessel_params.py       # Vessel parameters
│   ├── sensor_params.py       # Sensor parameters
│   ├── controller_params.py   # Controller parameters
│   ├── communication_params.py # Communication parameters
│   └── database_params.py     # Database parameters
├── control/                    # Control module
│   ├── core/                  # Core control algorithms
│   │   ├── control_engine.py  # Controller engine
│   │   ├── pid_controller.py   # PID controller
│   │   ├── force_allocator.py # Force allocation
│   │   └── path_tracker.py    # Path tracking logic
│   └── estimation/            # State estimation
│       ├── eskf.py            # Error-state Kalman filter
│       └── angle_filter.py    # Angle sensor filtering
├── interaction/                # Interaction module
│   ├── server/                # Server components
│   │   ├── main.py           # Server entry point
│   │   ├── gateway.py        # Main gateway
│   │   ├── communication/     # Communication modules
│   │   │   ├── websocket_server.py
│   │   │   ├── modbus_client.py
│   │   │   └── protocol.py
│   │   └── database/         # Data storage
│   │       └── time_series_db.py
│   └── client/               # Web client
│       ├── index.html        # Main HTML page
│       ├── js/               # JavaScript modules
│       ├── static/           # CSS and assets
│       ├── templates/        # HTML templates
│       └── README.md        # Client documentation
├── simulation/                # Simulation module
│   ├── main.py              # Simulation entry point
│   ├── modbus_server.py    # ModbusTCP server
│   ├── path_generator.py   # Path generation
│   ├── path_tracking_sim.py # Path tracking simulation
│   ├── sensors/             # Sensor simulation
│   │   ├── gps.py          # GPS simulation
│   │   ├── imu.py          # IMU simulation
│   │   ├── angle_sensor.py # Angle sensor simulation
│   │   └── encoder.py     # Encoder simulation
│   └── environment/         # Environment disturbance
├── scripts/                   # Shell scripts
│   ├── start_server.sh     # Linux server startup
│   ├── stop_server.bat     # Windows server stop
│   ├── diagnose_network.sh  # Network diagnostics
│   └── test_system.sh      # System test
└── tests/                    # Unit tests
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
- Protocol definitions: `protocol.py`
- Database: `supply_platform.db`

## Dependencies
See `requirements.txt`:
- numpy: Numerical computations
- scipy: Integration and optimization
- matplotlib: Visualization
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