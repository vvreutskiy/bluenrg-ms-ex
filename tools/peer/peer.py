# /// script
# requires-python = ">=3.11"
# dependencies = ["bleak>=0.22"]
# ///
"""BLE peer for bluenrg-ms hardware tests (bleak: Windows, BlueZ, macOS).

uv run tools/peer/peer.py scan   [--name bluenrg-ms] [--timeout 20] [--rssi N]
uv run tools/peer/peer.py notify [--name bluenrg-ms] [--timeout 20] [--count 3]

Exit code 0 = pass, 1 = fail.
"""

import argparse
import asyncio
import statistics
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


async def rssi(address: str, n: int, timeout: float) -> bool:
    """Collect the RSSI of n advertising reports from one device (by address)."""
    xs: list[int] = []
    done = asyncio.Event()

    def on_adv(dev, adv):
        if dev.address == address:
            xs.append(adv.rssi)
            print(f"report {len(xs)}: {adv.rssi} dBm")
            if len(xs) >= n:
                done.set()

    async with BleakScanner(detection_callback=on_adv):
        try:
            await asyncio.wait_for(done.wait(), timeout)
        except TimeoutError:
            pass
    if xs:
        print(f"median rssi: {statistics.median(xs)} dBm over {len(xs)} reports")
    if len(xs) < n:
        print(f"FAIL: {len(xs)} of {n} reports in {timeout:.0f} s")
        return False
    print(f"PASS: {len(xs)} reports")
    return True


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
    ap.add_argument("--rssi", type=int, default=0, help="scan: collect N advertising reports and print the median RSSI")
    a = ap.parse_args()
    dev = await find(a.name, a.timeout)
    if dev is None:
        return 1
    if a.cmd == "scan":
        if a.rssi > 0:
            return 0 if await rssi(dev.address, a.rssi, a.timeout) else 1
        print("PASS: advertising seen")
        return 0
    return 0 if await notify(dev, a.count, a.timeout) else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
