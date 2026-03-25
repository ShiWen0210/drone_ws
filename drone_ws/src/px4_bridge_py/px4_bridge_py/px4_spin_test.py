import asyncio
import sys
from pathlib import Path
from mavsdk import System

try:
    from mavsdk.offboard import Attitude, Thrust
except Exception:
    Attitude = None
    Thrust = None


async def run_spin_test(device: str, baud: int, spin_time: float = 3.0):
    drone = System()
    # address resolution (same logic as px4_mission.py)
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

    print("Arming (ensure props removed before proceeding)")
    await drone.action.arm()
    await asyncio.sleep(1)

    if Attitude is None or Thrust is None:
        print("Offboard plugin or required types not available in this MAVSDK build.")
        print("Disarming and exiting.")
        try:
            await drone.action.disarm()
        except Exception:
            pass
        return

    print("Starting offboard to control motor thrust")
    # send an initial zero thrust setpoint then start offboard
    try:
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0), Thrust(0.0))
        await drone.offboard.start()
    except Exception as e:
        print("Failed to start offboard:", e)
        print("Disarming and exiting.")
        try:
            await drone.action.disarm()
        except Exception:
            pass
        return

    # Ramp up thrust, hold, then ramp down
    steps = 10
    max_thrust = 0.6
    print(f"Ramping up thrust to {max_thrust} over {spin_time} seconds")
    for i in range(steps):
        t = (i + 1) / steps * max_thrust
        print(f"  thrust={t:.3f}")
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0), Thrust(t))
        await asyncio.sleep(spin_time / steps)

    print("Holding peak thrust for 0.5s")
    await asyncio.sleep(0.5)

    print("Ramping down thrust")
    for i in range(steps):
        t = max_thrust * (1 - (i + 1) / steps)
        print(f"  thrust={t:.3f}")
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0), Thrust(t))
        await asyncio.sleep(0.2)

    print("Stopping offboard and disarming")
    try:
        await drone.offboard.stop()
    except Exception as e:
        print("Offboard stop error:", e)

    try:
        await drone.action.disarm()
    except Exception:
        pass


def main():
    if len(sys.argv) >= 3:
        device = sys.argv[1]
        baud = int(sys.argv[2])
    else:
        device = "/dev/ttyUSB0"
        baud = 921600

    # default spin time 3s
    spin_time = 3.0
    if len(sys.argv) >= 4:
        try:
            spin_time = float(sys.argv[3])
        except Exception:
            pass

    try:
        asyncio.run(run_spin_test(device, baud, spin_time))
    except KeyboardInterrupt:
        print("Spin test aborted by user")


if __name__ == '__main__':
    main()
