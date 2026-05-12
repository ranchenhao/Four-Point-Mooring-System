# Marine Vessel 3-DOF Positioning Control System

A Python-based marine vessel three-degree-of-freedom positioning control system with modular architecture, supporting both simulation and real hardware operation.

## System Architecture

The system consists of three independent modules:

### 1. Control Module
Pure logic computation module providing positioning control algorithms without hardware I/O or network dependencies.

**Core Features:**
- State estimation (ESKF - Error-State Kalman Filter)
- Path tracking algorithm
- PID 3-DOF controller
- Force allocation
- Angle sensor filtering

### 2. Interaction Module
Gateway and scheduling module responsible for communication, parameter management, and safety logic.

**Core Features:**
- WebSocket server (Web UI communication)
- ModbusTCP client (communication with simulation/PLC)
- Dual-thread control loop (10Hz control + 1Hz state push)
- Time-series database (SQLite data storage)
- Online parameter adjustment

### 3. Simulation Module
Physical environment simulation module providing complete dynamics models and sensor simulation.

**Core Features:**
- Complete vessel dynamics simulation
- Environmental disturbances (wind, waves, current)
- Sensor data generation (GPS, IMU, angle sensors, encoders)
- Sensor noise injection
- ModbusTCP server interface

## Quick Start

### Install Dependencies

```bash
pip install -r requirements.txt
```

### Start System

#### Linux/WSL Environment

1. **One-click startup:**
   ```bash
   bash scripts/start_server.sh
   ```

2. **Stop services:**
   ```bash
   # Press Ctrl+C or run
   pkill -f "start_server.sh"
   ```

3. **Network diagnostics:**
   ```bash
   bash scripts/diagnose_network.sh
   ```

Access in browser: `http://localhost:8000`

#### Windows Environment

1. **Quick start:**
   ```
   Double-click: scripts\quick_start.bat
   ```

2. **Detailed startup:**
   ```cmd
   scripts\start_server.bat
   ```

3. **Stop services:**
   ```cmd
   scripts\stop_server.bat
   ```

#### Manual Startup (Per Module)

**1. Start Simulation Server:**

```bash
cd simulation
python main.py
```

Simulation server runs on ModbusTCP port 10502.

**2. Start Interaction Server:**

```bash
cd interaction/server
python main.py
```

Interaction server runs on:
- WebSocket server: `ws://localhost:8765`
- Web UI HTTP server: `http://localhost:8000`

**3. Access Web Interface:**

In browser, open: `http://localhost:8000`

### Test Control Module

```bash
cd control
python -m pytest tests/
```

## System Usage

### Auto Mode

1. Switch to "Auto" mode in Web UI
2. Upload path file (JSON format)
3. Set target translation velocity
4. Click "Start" button

### Manual Mode

1. Switch to "Manual" mode in Web UI
2. Use dual-axis joystick for translation velocity control
3. Use single-axis joystick for heading control
4. Click "Start" button

## Path File Format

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

## Data Storage

Sensor raw data and control outputs are automatically saved to SQLite database:
- Database location: `data/supply_platform.db`
- Data retention: 30 days (configurable)

## Configuration

All system parameters are centralized in `config/` directory:

- `vessel_params.py`: Vessel physical parameters
- `sensor_params.py`: Sensor parameters
- `controller_params.py`: Controller parameters
- `communication_params.py`: Communication parameters
- `database_params.py`: Database parameters

## Project Structure

```
supply_platform/
├── common/                    # Shared utilities
│   ├── dynamics/              # Dynamics models
│   └── utils/                 # Utility functions
├── config/                    # Configuration management
├── control/                   # Control module
│   ├── core/                  # Core algorithms
│   └── estimation/           # State estimation
├── interaction/               # Interaction module
│   ├── server/               # Server components
│   │   ├── communication/    # Communication modules
│   │   └── database/        # Database
│   └── client/               # Web client
├── simulation/               # Simulation module
│   ├── sensors/             # Sensor simulation
│   └── environment/         # Environment disturbance
├── scripts/                  # Shell scripts
└── tests/                   # Unit tests
```

## Technology Stack

- **Numerical Computing**: NumPy, SciPy
- **Network Communication**: WebSockets, ModbusTCP
- **Web Service**: Flask
- **Data Storage**: SQLite
- **Visualization**: Matplotlib

## Architecture Principles

### Control Module
- Pure logic computation, no I/O dependencies
- Thread-safe API design
- Minimal internal state

### Interaction Module
- Gateway mode, only for scheduling
- Dual-thread model (control loop + state push)
- Parameter management and safety logic

### Simulation Module
- Complete physical dynamics
- ModbusTCP server interface
- Sensor noise injection
- Independent operation

## Documentation

- [AGENTS.md](AGENTS.md) - Developer guide
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) - Architecture design
- [docs/API_REFERENCE.md](docs/API_REFERENCE.md) - API reference
- [docs/WEB_UI_IMPLEMENTATION.md](docs/WEB_UI_IMPLEMENTATION.md) - Web UI implementation
- [docs/WSL_SETUP.md](docs/WSL_SETUP.md) - WSL setup guide
- [interaction/client/README.md](interaction/client/README.md) - Web client usage

## License

This project uses MIT license.

## Contributing

Issues and Pull Requests are welcome!