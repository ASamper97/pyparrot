"""
Minimal swarm demo: connect N Mambos over Bluetooth LE at the same time, take off together,
hover, land together.

Works on Windows, Linux and macOS (bleak). Find your drones' addresses first with:

    python -m pyparrot.scripts.findMinidrone

Then, FIRST run without flying (connect, read battery, disconnect):

    python examples/demoMamboSwarm.py --dry-run AA:BB:CC:DD:EE:01 AA:BB:CC:DD:EE:02

And when that works, fly (indoors, clear space, ~2 m between drones):

    python examples/demoMamboSwarm.py --hover 5 AA:BB:CC:DD:EE:01 AA:BB:CC:DD:EE:02

Press Ctrl+C at any time: every drone that is flying lands.

Safety: if any drone fails to connect, NO drone takes off (use --allow-partial to override).
"""
import argparse
import threading
import time

from pyparrot.Minidrone import Mambo


class SwarmMember(threading.Thread):
    def __init__(self, index, address, args, connected_barrier, decision_event, stop_event, results):
        super().__init__(name="mambo-%d" % index, daemon=True)
        self.index = index
        self.address = address
        self.args = args
        self.connected_barrier = connected_barrier
        self.decision_event = decision_event
        self.stop_event = stop_event
        self.results = results
        self.mambo = None

    def log(self, msg):
        print("[%s %s] %s" % (self.name, self.address, msg), flush=True)

    def run(self):
        self.results[self.index] = {"address": self.address, "connected": False, "flew": False}
        self.mambo = Mambo(self.address, use_wifi=False)
        try:
            ok = self.mambo.connect(num_retries=3)
            self.results[self.index]["connected"] = ok
            self.log("connected" if ok else "FAILED to connect")

            if ok:
                self.mambo.smart_sleep(2)
                self.mambo.ask_for_state_update()
                self.mambo.smart_sleep(2)
                self.results[self.index]["battery"] = self.mambo.sensors.battery
                self.log("battery %s%%" % self.mambo.sensors.battery)

            # wait until every drone has tried to connect, then the main thread decides
            self.connected_barrier.wait(timeout=120)
            if not ok or self.args.dry_run:
                return

            # wait for the go/no-go decision from the main thread
            self.decision_event.wait(timeout=60)
            if not self.decision_event.is_set() or self.stop_event.is_set():
                return

            self.log("taking off")
            # mark as flying BEFORE the takeoff so it always lands, even if takeoff is interrupted
            self.results[self.index]["flew"] = True
            self.mambo.safe_takeoff(5)

            end = time.monotonic() + self.args.hover
            while time.monotonic() < end and not self.stop_event.is_set():
                self.mambo.smart_sleep(0.2)

            if self.args.turn and not self.stop_event.is_set():
                self.log("turning %d degrees" % self.args.turn)
                self.mambo.turn_degrees(self.args.turn)
                self.mambo.smart_sleep(2)

        except threading.BrokenBarrierError:
            self.log("swarm sync aborted")
        except Exception as e:
            self.log("ERROR: %s" % e)
        finally:
            if self.results[self.index].get("flew"):
                self.log("landing")
                try:
                    # always send one land command: safe_land() alone does nothing if the
                    # drone's flying state has not been reported yet
                    self.mambo.land()
                    self.mambo.safe_land(5)
                    self.mambo.smart_sleep(2)
                except Exception as e:
                    self.log("landing error: %s" % e)
            if self.mambo.drone_connection is not None:
                self.mambo.disconnect()
            self.log("disconnected")


def main():
    parser = argparse.ArgumentParser(description="Fly several Parrot Mambos together over BLE")
    parser.add_argument("addresses", nargs="+", help="BLE addresses of the drones")
    parser.add_argument("--hover", type=float, default=5.0, help="seconds to hover (default 5)")
    parser.add_argument("--turn", type=int, default=0, help="optional synchronized turn in degrees")
    parser.add_argument("--dry-run", action="store_true", help="connect and read battery only, do not fly")
    parser.add_argument("--allow-partial", action="store_true",
                        help="fly with the drones that connected even if some failed")
    parser.add_argument("--min-battery", type=int, default=30, help="refuse to fly below this battery %% (default 30)")
    args = parser.parse_args()

    n = len(args.addresses)
    # n workers + the main thread meet once every drone has tried to connect
    connected_barrier = threading.Barrier(n + 1)
    # set by the main thread once it has decided go / no-go (stop_event set = no-go)
    decision_event = threading.Event()
    stop_event = threading.Event()
    results = [None] * n

    members = [SwarmMember(i, a, args, connected_barrier, decision_event, stop_event, results)
               for i, a in enumerate(args.addresses)]
    for m in members:
        m.start()

    try:
        connected_barrier.wait(timeout=180)

        connected = [r for r in results if r and r["connected"]]
        print("\n%d/%d drones connected" % (len(connected), n))
        for r in results:
            print("  %s connected=%s battery=%s" % (r["address"], r["connected"], r.get("battery")))

        go = not args.dry_run
        if len(connected) < n and not args.allow_partial:
            print("Not all drones connected: NOT flying (use --allow-partial to override)")
            go = False
        if not connected:
            go = False
        low = [r for r in connected if r.get("battery") is not None and r["battery"] < args.min_battery]
        if low:
            print("Battery below %d%% on %s: NOT flying" % (args.min_battery, ", ".join(r["address"] for r in low)))
            go = False

        if not go:
            stop_event.set()
        decision_event.set()

        while any(m.is_alive() for m in members):
            time.sleep(0.2)

    except KeyboardInterrupt:
        print("\nCtrl+C: landing every drone")
        stop_event.set()
        decision_event.set()
        connected_barrier.abort()
        for m in members:
            m.join(timeout=15)

    print("done")


if __name__ == "__main__":
    main()
