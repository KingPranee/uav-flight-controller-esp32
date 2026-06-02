#!/usr/bin/env python3
"""Quick MAVLink connectivity test — prints heartbeat and attitude."""
from pymavlink import mavutil, mavwp
import sys, time

url = sys.argv[1] if len(sys.argv) > 1 else "udp:127.0.0.1:14550"
print(f"Connecting to {url} ...")
m = mavutil.mavlink_connection(url)
m.wait_heartbeat(timeout=10)
print(f"Connected: sysid={m.target_system} compid={m.target_component}")
for _ in range(20):
    msg = m.recv_match(type=["ATTITUDE","SYS_STATUS"], blocking=True, timeout=2)
    if msg: print(msg)
