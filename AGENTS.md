# AGENTS.md

## Project Overview
Python-based marine simulation system for vessel 3-DOF positioning control simulation. Not a typical Python package - consists of a single simulation application with modular structure.

## Essential Commands

### Main Execution
```bash
cd mooring_simulation
python main.py                 # Full 200-second simulation
python test_integration.py    # Quick 5-second integration test
```

### Setup & Dependencies
```bash
pip install numpy scipy matplotlib
```

### Results Viewing
Results saved to `results_mooring_simulation/` (full simulation) and `test_results/` (integration test). Generated files:
- PNG trajectory plots
- CSV data files  
- Statistical reports

## Critical Project Structure

```
mooring_simulation/
├── main.py                  # Main simulation entry point
├── config/params.py         # All parameters in centralized config classes
├── dynamics/               # Physics models (vessel, rope)
├── sensors/                # Sensor simulations (GPS, IMU, angles, encoders)  
├── estimation/             # State estimation (ESKF, angle filters)
├── control/                # Control algorithms (PID, force allocation)
├── environment/            # Trajectory generation, disturbances
├── utils/                  # Data logging, rotation math
└── visualization/          # Plot generation
```

## Key Configuration

### Centralized Parameters
- All simulation parameters in `config/params.py` using parameter classes
- No scattered config files - modify parameters there only
- Key classes: `VesselParams`, `SensorParams`, `ControllerParams`, `SimulationParams`

### Simulation Parameters
- Simulation time: 200s (main), 5s (test)
- Time step: 0.1s
- Integrator: RK4 (configurable to Euler)
- Initial state: [0,0,0,0,0,0] position/velocity

## Important Conventions

### Data Structure
- State vector: [x, y, θ, vx, vy, ωθ] (position, velocity, angular velocity)
- Results stored as multi-column CSV files
- Visualization uses matplotlib with high DPI (300)

### Module Integration
- Main simulation follows fixed order: trajectory → sensors → estimation → control → allocation → dynamics
- ESKF requires careful initialization before first prediction/update
- Force allocation handles anti-windup and motor torque limits

### Testing
- Integration test (`test_integration.py`) provides quick validation
- Real simulation takes 2-3 minutes to complete
- Results directories must exist before running (auto-created)

## Common Pitfalls

### Numerical Stability
- Check for singular mass matrices in vessel dynamics
- Adjust tension allocation if force allocation fails
- Verify RK4 integration step size for stability

### Sensor Noise
- GPS: 0.5m standard deviation
- IMU: 0.01 rad/s angular velocity noise  
- Angle sensors: 0.5° standard deviation
- Encoders: 0.02m length measurement noise

### Control Limits
- Position control outputs limited to ±30kN
- Torque outputs limited to ±100kN·m
- Motor time constant: 0.1s
- Integral windup protection enabled

## File Naming
- Results auto-generated with timestamps
- CSV headers follow: `time,true_x,true_y,est_x,est_y,target_x,target_y,control_fx,control_fy,control_mz`
- Plot files: `trajectory_comparison.png`, `position_error.png`, etc.

## Dependencies
- numpy: All numerical computations
- scipy: RK4 integration, mathematical functions
- matplotlib: Visualization and plotting
- No external control libraries - PID and ESKF implemented from scratch