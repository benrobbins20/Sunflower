# Live view of the Sunflower BLE interface: reads and decodes every characteristic once per second.
# Usage:  uv run --with bleak python tools/ble_monitor.py            (monitor only)
#         uv run --with bleak python tools/ble_monitor.py manual 45 90  (manual mode, pan 45, tilt 90)
#         uv run --with bleak python tools/ble_monitor.py auto          (back to tracking)
import asyncio, struct, sys
from bleak import BleakClient, BleakScanner

SERVO_A = "bb72f181-1f2d-4205-8edf-776ffd522cf4"
SERVO_B = "0c8fd32b-3e6f-49e1-b855-405d6a1c376e"
MODE    = "e8420e6b-46e9-46ce-9bdd-bf2979cd871f"
INA     = "5c6dbda8-3fa5-437c-9f24-132d3069e5d9"
PHOTO   = "dde2068c-516c-4580-8ec3-2fb67929e372"
BATTERY = "205f066d-5d7d-4d8a-9929-e7eef2a62cf5"

async def main(args):
    dev = await BleakScanner.find_device_by_name("Sunflower", timeout=10)
    if dev is None:
        sys.exit("Sunflower not found (advertising? another phone connected?)")
    async with BleakClient(dev) as c:
        print("connected", dev.address)
        if args[:1] == ["manual"]:
            await c.write_gatt_char(MODE, bytes([1]), response=True)
            if len(args) > 1: await c.write_gatt_char(SERVO_A, bytes([int(args[1])]), response=True)
            if len(args) > 2: await c.write_gatt_char(SERVO_B, bytes([int(args[2])]), response=True)
        elif args[:1] == ["auto"]:
            await c.write_gatt_char(MODE, bytes([0]), response=True)
        while True:
            a    = (await c.read_gatt_char(SERVO_A))[0]
            b    = (await c.read_gatt_char(SERVO_B))[0]
            mode = (await c.read_gatt_char(MODE))[0]
            v, i, p = struct.unpack("<3f", await c.read_gatt_char(INA))
            pd   = struct.unpack("<4f", await c.read_gatt_char(PHOTO))
            vb,  = struct.unpack("<f",  await c.read_gatt_char(BATTERY))
            print(f"{'MAN' if mode else 'AUTO'}  pan {a:3d}  tilt {b:3d} | "
                  f"INA {v:7.1f} mV {i:7.2f} mA {p:7.2f} mW | "
                  f"PD {pd[0]:5.0f} {pd[1]:5.0f} {pd[2]:5.0f} {pd[3]:5.0f} mV | "
                  f"VBAT {vb:6.0f} mV")
            await asyncio.sleep(1)

asyncio.run(main(sys.argv[1:]))