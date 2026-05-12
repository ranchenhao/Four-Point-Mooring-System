# Windows/WSL Environment Usage Guide

This guide is specifically for running the Marine Vessel 3-DOF Positioning Control System on Windows using WSL.

## System Requirements

- Windows 10/11
- WSL2 (Recommended version 2.0.0+)
- Ubuntu 20.04/22.04
- Python 3.8+
- Modern browser (Chrome/Edge/Firefox)

## Quick Start

### Method 1: One-Click Start (Recommended)

1. In File Explorer, navigate to project directory
2. Double-click `scripts\quick_start.bat`
3. Wait for services to start, browser will open automatically

### Method 2: Command Line Start

```cmd
cd C:\path\to\supply_platform
scripts\start_server.bat
```

### Method 3: Start in WSL

```bash
cd /home/ubuntu/Documents/supply_platform
bash scripts/start_server.sh
```

## Service Port Description

The system uses the following ports:

| Port | Service | Purpose |
|------|---------|---------|
| 8000 | HTTP | Web UI |
| 8765 | WebSocket | Real-time communication |
| 10502 | ModbusTCP | Simulation service |

## Access Methods

### Access in Windows Browser

**Primary Method (Recommended):**
```
http://localhost:8000
```

**Alternative Method (if localhost unavailable):**
```bash
# Get WSL IP address
wsl hostname -I

# Then access (assuming IP is 172.18.252.184)
http://172.18.252.184:8000
```

### WebSocket Connection

The system automatically detects the best connection address, supporting:

- `ws://localhost:8765` (local connection)
- `ws://<WSL_IP>:8765` (IP address connection)

## Common Issues

### 1. Browser Shows "Not Connected"

**Possible Causes:**
- Services not fully started
- WSL2 localhost forwarding issue
- Firewall blocking

**Solution:**
```cmd
# Run diagnostics tool
scripts\diagnose_network.bat
```

### 2. Cannot Access After Service Starts

**Check Steps:**

1. **Verify services are running:**
   ```cmd
   # Check port usage
   netstat -ano | findstr ":8000"
   netstat -ano | findstr ":8765"
   ```

2. **Restart WSL:**
   ```cmd
   wsl --shutdown
   # Then restart WSL and run startup script
   ```

3. **Check WSL network:**
   ```bash
   # Run in WSL
   hostname -I
   curl http://localhost:8000
   ```

### 3. Port Already in Use

**Solution:**

```cmd
# Stop existing services
scripts\stop_server.bat

# Manually terminate process using port
netstat -ano | findstr ":8000"
taskkill /PID <ProcessID> /F
```

### 4. WSL2 localhost Forwarding Issue

**Symptoms:**
- Services work inside WSL, but Windows cannot access
- Diagnostics show port listening but cannot connect

**Solution:**

1. **Check WSL configuration:**
   Create or edit `%USERPROFILE%\.wslconfig` in Windows:
   ```ini
   [wsl2]
   localhostForwarding=true
   ```

2. **Restart WSL:**
   ```cmd
   wsl --shutdown
   ```

3. **Firewall Settings:**
   - Allow Windows Firewall for WSL ports
   - Or temporarily disable firewall for testing

## Network Diagnostics Tool

### Windows Diagnostics

```cmd
scripts\diagnose_network.bat
```

Output includes:
- WSL environment check
- Port usage status
- Service connection test
- Comprehensive issue diagnosis

### WSL Internal Diagnostics

```bash
bash scripts/diagnose_network.sh
```

Output includes:
- WSL network interface status
- Process running status
- Internal connection test
- Log file check

## Advanced Configuration

### Modify Ports

Edit `config/communication_params.py`:

```python
class CommunicationParams:
    def __init__(self):
        self.websocket_host = '0.0.0.0'
        self.websocket_port = 8765      # Modify WebSocket port
        self.modbus_host = 'localhost'
        self.modbus_port = 10502          # Modify Modbus port
```

### Cross-Network Access

To access from other devices:

1. **Modify binding address:**
   ```python
   # config/communication_params.py
   self.websocket_host = '0.0.0.0'  # Already default
   ```

2. **Configure Windows Firewall:**
   - Allow inbound connections for ports 8000, 8765, 502
   - Or add firewall rules

3. **Use WSL IP for access:**
   ```bash
   # Get WSL IP
   hostname -I
   # Access from other devices: http://<WSL_IP>:8000
   ```

## Performance Optimization

### Reduce WSL Startup Time

1. **Keep WSL running:** Avoid frequently shutting down WSL
2. **Use WSL2:** Better performance than WSL1
3. **Adjust resource allocation:**
   ```ini
   # %USERPROFILE%\.wslconfig
   [wsl2]
   memory=4GB
   processors=2
   swap=2GB
   ```

### Optimize Browser Performance

- Use Chrome or Edge (recommended)
- Close unnecessary browser extensions
- Enable hardware acceleration

## Development Debugging

### View Logs

**Service Logs:**
```bash
# View service output in WSL
# Service logs are displayed directly in startup terminal
```

**Database Logs:**
```bash
# SQLite database location
ls -lh data/supply_platform.db
```

### Debug Mode

**Enable detailed logging:**

Modify `scripts/start_server.sh`:
```bash
# Add debug flags
export PYTHONUNBUFFERED=1
export DEBUG=1
```

**Browser Developer Tools:**
- F12 to open developer tools
- Check Console tab for WebSocket connection logs
- Check Network tab for request status

## Fault Recovery

### Complete Reset

For serious issues, perform complete reset:

```cmd
# 1. Stop all services
scripts\stop_server.bat

# 2. Restart WSL
wsl --shutdown

# 3. Clean temporary files (in WSL)
cd /home/ubuntu/Documents/supply_platform
rm -rf data/*.db
mkdir -p data

# 4. Restart
scripts\start_server.bat
```

### Automatic Service Crash Recovery

Startup script already includes auto-recovery:
- Check service status every 5 seconds
- Auto-restart on crash
- No manual intervention needed

## File Path Mapping

### Windows to WSL Path

```
Windows path: C:\Users\YourName\Documents\supply_platform
WSL path:    /mnt/c/Users/YourName/Documents/supply_platform
Project path:   /home/ubuntu/Documents/supply_platform
```

### Recommended Project Location

To avoid path issues, place project in user home directory:

```
Windows: C:\Users\YourName\Documents\supply_platform
WSL:     /home/ubuntu/Documents/supply_platform
```

## Updates and Maintenance

### Update System Dependencies

```bash
# Update Python packages
pip install --upgrade numpy scipy matplotlib websockets pymodbus flask

# Update system packages
sudo apt update
sudo apt upgrade
```

### Backup Data

```bash
# Backup database
cp data/supply_platform.db data/supply_platform_backup.db

# Backup configuration
cp -r config/ config_backup/
```

## Technical Support

If you encounter issues not covered in this guide:

1. Run diagnostics tool to collect information
2. Check browser console for errors
3. View service terminal logs
4. Submit Issue with diagnostics results

## Additional Resources

- [Main README.md](../README.md) - Project overview
- [AGENTS.md](../AGENTS.md) - Developer guide
- [interaction/client/README.md](../interaction/client/README.md) - Web UI detailed guide