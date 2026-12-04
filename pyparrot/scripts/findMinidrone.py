"""
Find the BLE address of every Parrot Mambo / Swing nearby. To run this:

    python -m pyparrot.scripts.findMinidrone            (scans for 10 s)
    python -m pyparrot.scripts.findMinidrone --timeout 20

Works on Windows, Linux and macOS (uses bleak). On Linux no sudo is needed with bleak.
On macOS the "address" printed is a CoreBluetooth UUID; use it as the address anyway.

Make sure the drones are switched on and NOT connected to a phone app.

Original author: Amy McGovern. bleak port: ASamper97 fork.
"""
import argparse
import asyncio

from bleak import BleakScanner

MINIDRONE_NAMES = ("Mambo", "Swing")


async def _scan(timeout):
    found = await BleakScanner.discover(timeout=timeout, return_adv=True)
    drones = []
    for device, adv in found.values():
        name = adv.local_name or device.name or ""
        if any(n in name for n in MINIDRONE_NAMES):
            drones.append({"address": device.address, "name": name, "rssi": adv.rssi})
    drones.sort(key=lambda d: d["rssi"], reverse=True)
    return drones


def find_minidrones(timeout=10.0):
    """
    Scan for minidrones.

    :param timeout: seconds to scan
    :return: list of dicts {"address", "name", "rssi"}, strongest signal first
    """
    return asyncio.run(_scan(timeout))


def main():
    parser = argparse.ArgumentParser(description="Find Parrot Mambo / Swing drones over Bluetooth LE")
    parser.add_argument("--timeout", type=float, default=10.0, help="seconds to scan (default 10)")
    args = parser.parse_args()

    print("Scanning for %.0f s..." % args.timeout)
    drones = find_minidrones(args.timeout)
    if not drones:
        print("No Mambo/Swing found. Are they on, charged and not connected to a phone?")
        return

    for d in drones:
        print("FOUND %-20s address %s  RSSI %d dB" % (d["name"], d["address"], d["rssi"]))

    print("\nAddresses (copy into your script):")
    print(" ".join(d["address"] for d in drones))


if __name__ == "__main__":
    main()
