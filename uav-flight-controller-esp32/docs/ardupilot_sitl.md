# ArduPilot SITL Setup Guide

## Environment

- **OS:** Ubuntu 22.04 LTS (tested)
- **Python:** 3.10–3.12

---

## Critical Dependency Note

> ⚠️ **empy must be pinned to 3.3.4**
>
> ArduPilot and PX4 both use the `empy` templating library for build scripts. Version 4.x changed its API and breaks the build with:
> ```
> AttributeError: module 'em' has no attribute 'BUFFERED_OPT'
> ```
>
> **Always install:** `pip install empy==3.3.4`

---

## Installation Steps

### 1. Clone ArduPilot

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
```

### 2. Install Prerequisites

```bash
# Install system + Python deps (official script)
Tools/environment_install/install-prereqs-ubuntu.sh -y
source ~/.profile

# Override empy with correct version
pip3 install empy==3.3.4 --force-reinstall

# Verify
python3 -c "import em; print(em.__version__)"  # Must print: 3.3.4
```

### 3. Configure and Build

```bash
# Configure for SITL
./waf configure --board sitl

# Build ArduCopter
./waf copter

# Build ArduPlane (for fixed-wing/EDF projects)
./waf plane
```

### 4. Run ArduCopter SITL

```bash
# Basic with map and console
cd ArduCopter
sim_vehicle.py -v ArduCopter --console --map

# With QGroundControl output
sim_vehicle.py -v ArduCopter --console --map --out=udp:127.0.0.1:14550

# With specific frame type (octorotor)
sim_vehicle.py -v ArduCopter -f octa --console --map
```

### 5. Available Frame Types

| Flag | Frame |
|---|---|
| `quad` | Default quadrotor |
| `hexa` | Hexarotor |
| `octa` | Octorotor (standard) |
| `octa-quad` | X8 coaxial |
| `+` | Plus-frame quad |
| `Y6` | Y6 tricopter |

---

## MAVProxy Commands (in SITL console)

```bash
# Arm and takeoff
arm throttle
mode GUIDED
takeoff 10

# Check parameters
param fetch
param show ARMING*

# Load parameter file
param load /path/to/params.parm

# Switch to loiter
mode LOITER
```

---

## Connecting External Tools

### QGroundControl
- Listens on UDP 14550 automatically
- Start QGC → auto-connects to SITL

### Mission Planner
- Connect → UDP → port 14550

### pymavlink
```python
from pymavlink import mavutil
conn = mavutil.mavlink_connection('udp:127.0.0.1:14550')
conn.wait_heartbeat()
print("Connected:", conn.target_system)
```

### MAVSDK-Python
```python
import asyncio
from mavsdk import System

async def main():
    drone = System()
    await drone.connect(system_address="udp://:14540")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected!")
            break

asyncio.run(main())
```

---

## Common Issues

| Error | Cause | Fix |
|---|---|---|
| `AttributeError: module 'em'` | empy wrong version | `pip install empy==3.3.4 --force-reinstall` |
| `waf: command not found` | Not in ardupilot dir | `cd ardupilot && ./waf ...` |
| SITL crashes immediately | Missing dependencies | Re-run `install-prereqs-ubuntu.sh` |
| No map appears | Missing wxPython | `pip install wxPython` or run without `--map` |
| QGC won't connect | Firewall blocking UDP | `sudo ufw allow 14550/udp` |
