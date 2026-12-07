# /// script
# requires-python = ">=3.11"
# dependencies = ["bleak>=0.22"]
# ///
"""BLE peer for bluenrg-ms hardware tests (bleak: Windows, BlueZ, macOS).

uv run tools/peer/peer.py scan   [--name bluenrg-ms] [--timeout 20]
uv run tools/peer/peer.py notify [--name bluenrg-ms] [--timeout 20] [--count 3]

Exit code 0 = pass, 1 = fail.
"""

import argparse
import asyncio
import sys

from bleak import BleakClient, BleakScanner

BATTERY_LEVEL = "00002a19-0000-1000-8000-00805f9b34fb"


async def find(name: str, timeout: float):
    print(f"scanning up to {timeout:.0f} s for '{name}'")
    dev = await BleakScanner.find_device_by_name(name, timeout=timeout)
    if dev is None:
        print("FAIL: device not found")
    else:
        print(f"found {dev.name} at {dev.address}")
    return dev


async def notify(dev, count: int, timeout: float) -> bool:
    got: list[int] = []
    done = asyncio.Event()

    def on_notify(_char, data: bytearray):
        got.append(data[0])
        print(f"notify: battery level {data[0]}")
        if len(got) >= count:
            done.set()

    async with BleakClient(dev) as client:
        print(f"connected, MTU {client.mtu_size}")
        level = await client.read_gatt_char(BATTERY_LEVEL)
        print(f"read: battery level {level[0]}")
        await client.start_notify(BATTERY_LEVEL, on_notify)
        try:
            await asyncio.wait_for(done.wait(), timeout)
        except TimeoutError:
            print(f"FAIL: {len(got)} of {count} notifications in {timeout:.0f} s")
            return False
        await client.stop_notify(BATTERY_LEVEL)
    print(f"PASS: {len(got)} notifications")
    return True


async def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["scan", "notify"])
    ap.add_argument("--name", default="bluenrg-ms")
    ap.add_argument("--timeout", type=float, default=20)
    ap.add_argument("--count", type=int, default=3)
    a = ap.parse_args()
    dev = await find(a.name, a.timeout)
    if dev is None:
        return 1
    if a.cmd == "scan":
        print("PASS: advertising seen")
        return 0
    return 0 if await notify(dev, a.count, a.timeout) else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
