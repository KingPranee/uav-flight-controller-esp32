#!/bin/bash
# ============================================================
# ArduPilot SITL Setup Script — Ubuntu 22.04
# For ArduCopter simulation (UAV Flight Controller Dev)
# SSN College of Engineering | Spartan Aero Club
# ============================================================

set -e

echo "=============================================="
echo "  ArduPilot SITL Setup — Ubuntu 22.04"
echo "=============================================="

# ── System dependencies ────────────────────────────────────
echo "[1/6] Installing system dependencies..."
sudo apt update -q
sudo apt install -y \
  git python3 python3-pip python3-dev \
  python3-venv python3-wxgtk4.0 \
  libxml2-dev libxslt1-dev \
  python3-lxml python3-pexpect \
  gawk gcc-arm-none-eabi g++ \
  binutils-arm-none-eabi \
  libpython3-dev

# ── Python dependencies ────────────────────────────────────
echo "[2/6] Installing Python dependencies..."
echo "  ⚠ Pinning empy==3.3.4 (CRITICAL — newer versions break SITL build)"
pip3 install --user empy==3.3.4
pip3 install --user kconfiglib future lxml pymavlink MAVProxy

# Verify empy version
EMPY_VER=$(python3 -c "import em; print(em.__version__)" 2>/dev/null || echo "NOT FOUND")
if [[ "$EMPY_VER" != "3.3.4" ]]; then
  echo "  ✗ empy version is $EMPY_VER — expected 3.3.4!"
  echo "  Fix: pip3 install --user empy==3.3.4 --force-reinstall"
  exit 1
fi
echo "  ✓ empy version: $EMPY_VER"

# ── Clone ArduPilot ───────────────────────────────────────
echo "[3/6] Cloning ArduPilot..."
if [ -d "ardupilot" ]; then
  echo "  ardupilot/ already exists — pulling latest..."
  cd ardupilot && git pull && cd ..
else
  git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
fi

# ── Install ArduPilot tools ────────────────────────────────
echo "[4/6] Installing ArduPilot environment tools..."
cd ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
cd ..

# ── Configure waf ─────────────────────────────────────────
echo "[5/6] Configuring waf for SITL..."
cd ardupilot
./waf configure --board sitl
./waf copter
cd ..

echo "[6/6] Setup complete!"
echo ""
echo "========================================"
echo "  To start ArduCopter SITL:"
echo ""
echo "  cd ardupilot"
echo "  sim_vehicle.py -v ArduCopter --console --map"
echo ""
echo "  Tip: add --out=udp:127.0.0.1:14550 for QGC"
echo "========================================"
