import asyncio
import sys
import json
import yaml
from pathlib import Path
from mavsdk import System

async def run_mission(device: str, baud: int, takeoff_alt: float = 2.0, hover_time: float = 3.0):
    drone = System()
    # Support SITL/UDP/tcp and serial addresses.
    if device.lower() == 'sitl':
        address = 'udp://127.0.0.1:14540'
    elif device.startswith('udp://') or device.startswith('tcp://'):
        address = device
    elif device.startswith('udp:'):
        address = 'udp://' + device[4:]
    elif device.startswith('tcp:'):
        address = 'tcp://' + device[4:]
    else:
        address = f"serial://{device}:{baud}"

    print(f"Connecting to MAVSDK on {address}")
    await drone.connect(system_address=address)

    print("Waiting for connection...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected to vehicle")
            break
        await asyncio.sleep(0.1)

    print("Arming...")
    await drone.action.arm()
    await asyncio.sleep(1)

    print(f"Taking off to {takeoff_alt} m")
    await drone.action.set_takeoff_altitude(takeoff_alt)
    await drone.action.takeoff()

    # wait until reached roughly the altitude or timeout
    await asyncio.sleep(2 + hover_time)

    print(f"Hovering for {hover_time} seconds done, landing...")
    await drone.action.land()

    # wait until landed
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            print("Landed")
            break
        await asyncio.sleep(0.5)

    print("Disarming...")
    try:
        await drone.action.disarm()
    except Exception:
        pass


def main():
    # determine device and baud (first args)
    if len(sys.argv) >= 3:
        device = sys.argv[1]
        baud = int(sys.argv[2])
    else:
        device = "/dev/ttyUSB0"
        baud = 921600

    # Default mission params
    takeoff_alt = 2.0
    hover_time = 3.0

    # Try to load mission params from config file: <workspace>/config/mission.yaml
    try:
        base = Path(__file__).resolve()
        # px4_mission.py path: .../drone_ws/src/px4_bridge_py/px4_bridge_py/px4_mission.py
        # workspace (drone_ws) is four parents up
        workspace_dir = base.parents[4] if len(base.parents) >= 5 else base.parent
        cfg = workspace_dir / "config" / "mission.yaml"
        if cfg.is_file():
            with cfg.open("r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
            takeoff_alt = float(data.get("takeoff_alt", takeoff_alt))
            hover_time = float(data.get("hover_time", hover_time))
            print(f"Loaded mission config from {cfg}: takeoff_alt={takeoff_alt}, hover_time={hover_time}")
        else:
            print(f"Mission config not found at {cfg}, using defaults")
    except Exception as e:
        print("Failed to load mission config:", e)

    # Command-line overrides (takeoff_alt hover_time)
    if len(sys.argv) >= 5:
        try:
            takeoff_alt = float(sys.argv[3])
            hover_time = float(sys.argv[4])
        except Exception:
            print("Invalid numeric overrides, using config/default values")

    try:
        asyncio.run(run_mission(device, baud, takeoff_alt, hover_time))
    except KeyboardInterrupt:
        print("Mission aborted by user")


if __name__ == '__main__':
    main()
