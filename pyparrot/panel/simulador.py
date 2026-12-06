"""
Drones Parrot Mambo simulados para probar el panel sin hardware.

Sustituye BleakScanner y BleakClient dentro de pyparrot.networking.bleConnection por
versiones falsas que se comportan como un Mambo: confirman las órdenes, cambian de
estado al despegar y aterrizar, y envían la batería, que baja poco a poco en vuelo.
Todo el resto del código (Minidrone, BLEConnection, el panel) es el real.
"""
import asyncio
import random
import struct
import time

import pyparrot.networking.bleConnection as blec
from pyparrot.commandsandsensors.DroneCommandParser import DroneCommandParser

BASE = "-0800-9191-11e4-012d1540cb8e"

_parser = DroneCommandParser()
CMD_TAKEOFF = _parser.get_command_tuple("minidrone", "Piloting", "TakeOff")
CMD_LANDING = _parser.get_command_tuple("minidrone", "Piloting", "Landing")
CMD_EMERGENCY = _parser.get_command_tuple("minidrone", "Piloting", "Emergency")
CMD_ALLSTATES = _parser.get_command_tuple("common", "Common", "AllStates")

STATES = ["landed", "takingoff", "hovering", "flying", "landing", "emergency"]


class _Char:
    def __init__(self, uuid, properties):
        self.uuid = uuid
        self.properties = properties
        self.descriptors = []
        self.handle = hash(uuid) & 0xFFFF


class _Service:
    def __init__(self, uuid, chars):
        self.uuid = uuid
        self.characteristics = chars


def _services():
    def svc(short, ids, props):
        return _Service("9a66%s%s" % (short, BASE), [_Char("9a66%s%s%s" % (short[:2], c, BASE), props) for c in ids])
    return [
        _Service("00001800-0000-1000-8000-00805f9b34fb", []),
        svc("fa00", ["0a", "0b", "0c", "1e"], ["write-without-response"]),
        svc("fb00", ["0e", "0f", "1b", "1c"], ["notify"]),
        svc("fd21", ["22", "23", "24"], ["notify", "write-without-response"]),
        svc("fd51", ["52", "53", "54"], ["notify", "write-without-response"]),
    ]


class SimDrone:
    def __init__(self, address, name, battery):
        self.address = address
        self.name = name
        self.battery = battery
        self.state = 0
        self.rssi = random.randint(-75, -45)
        self.client = None
        self.seq = 0
        self.last_drain = time.monotonic()
        self.pcmd = []
        self.ultimo_pcmd = None        # (momento, flag, roll, pitch) del último PCMD recibido


DRONES = {}


def crear_drones(n=5):
    DRONES.clear()
    for i in range(1, n + 1):
        addr = "E0:14:00:00:00:%02X" % i
        nombre = "makey" if i == n and n > 1 else "Mambo_SIM%02d" % i   # uno renombrado, como en la vida real
        DRONES[addr] = SimDrone(addr, nombre, random.randint(55, 100))


class _Device:
    def __init__(self, drone):
        self.address = drone.address
        self.name = drone.name


class _Adv:
    def __init__(self, drone):
        self.local_name = drone.name
        self.rssi = drone.rssi + random.randint(-3, 3)


class SimScanner:
    @staticmethod
    async def discover(timeout=5.0, return_adv=False, **_):
        await asyncio.sleep(min(timeout, 1.5))
        found = {d.address: (_Device(d), _Adv(d)) for d in DRONES.values() if d.client is None}
        if return_adv:
            return found
        return [dev for dev, _ in found.values()]

    @staticmethod
    async def find_device_by_address(address, timeout=10.0, **_):
        await asyncio.sleep(0.3)
        d = DRONES.get(address)
        return _Device(d) if d else None


class SimClient:
    def __init__(self, device, disconnected_callback=None, **_):
        self.drone = DRONES[device.address]
        self.disconnected_callback = disconnected_callback
        self.services = _services()
        self.is_connected = False
        self.notifiers = {}
        self._task = None

    async def connect(self, **_):
        await asyncio.sleep(0.5)
        self.drone.client = self
        self.is_connected = True
        self._task = asyncio.get_running_loop().create_task(self._telemetry())

    async def disconnect(self):
        if self._task:
            self._task.cancel()
        if self.is_connected:
            self.is_connected = False
            self.drone.client = None
            # a Mambo that loses its link lands by itself in the simulation
            if self.drone.state in (1, 2, 3):
                self.drone.state = 0
            if self.disconnected_callback:
                self.disconnected_callback(self)

    async def start_notify(self, char, callback):
        self.notifiers[char.uuid] = callback

    async def write_gatt_descriptor(self, handle, data):
        pass

    async def write_gatt_char(self, uuid, data, response=None):
        if not self.is_connected:
            raise blec.BleakError("simulado: no conectado")
        loop = asyncio.get_running_loop()
        if uuid.startswith("9a66fa0a") and len(data) >= 13:
            # PCMD: flag, roll, pitch, yaw, vertical
            flag, roll, pitch, yaw, gaz = struct.unpack("<Bbbbb", bytes(data[6:11]))
            self.drone.pcmd.append((flag, roll, pitch, yaw, gaz))
            self.drone.ultimo_pcmd = (time.monotonic(), flag, roll, pitch)
        if uuid.startswith("9a66fa0b") and len(data) >= 6:
            seq = data[1]
            cmd = (data[2], data[3], struct.unpack("<H", data[4:6])[0])
            loop.call_later(0.05, self._notify, "1b", struct.pack("<BBB", 1, 0, seq))
            self._handle_command(cmd, loop)

    def _handle_command(self, cmd, loop):
        d = self.drone
        if cmd == CMD_TAKEOFF and d.state == 0:
            if d.battery < 10:
                return
            self._set_state(1)
            loop.call_later(1.5, self._set_state_if, 1, 2)
        elif cmd == CMD_LANDING and d.state in (1, 2, 3):
            self._set_state(4)
            loop.call_later(1.5, self._set_state_if, 4, 0)
        elif cmd == CMD_EMERGENCY and d.state != 0:
            self._set_state(5)
            loop.call_later(0.6, self._set_state_if, 5, 0)
        elif cmd == CMD_ALLSTATES:
            self._send_battery()
            self._send_state()

    def _notify(self, char_id, payload):
        cb = self.notifiers.get("9a66fb%s%s" % (char_id, BASE))
        if cb and self.is_connected:
            cb(None, bytearray(payload))

    def _next_seq(self):
        self.drone.seq = (self.drone.seq + 1) % 256
        return self.drone.seq

    def _send_battery(self):
        self._notify("0f", struct.pack("<BBBBHB", 2, self._next_seq(), 0, 5, 1, int(self.drone.battery)))

    def _send_state(self):
        self._notify("0e", struct.pack("<BBBBHI", 4, self._next_seq(), 2, 3, 1, self.drone.state))

    def _set_state(self, state):
        self.drone.state = state
        self._send_state()

    def _set_state_if(self, expected, new):
        if self.drone.state == expected:
            self._set_state(new)

    async def _telemetry(self):
        try:
            while True:
                await asyncio.sleep(2.0)
                d = self.drone
                if d.state in (1, 2, 3, 4):
                    d.battery = max(0, d.battery - 1)
                self._send_battery()
        except asyncio.CancelledError:
            pass


def activar(n=5):
    """Sustituye el Bluetooth real por drones simulados."""
    crear_drones(n)
    blec.BleakScanner = SimScanner
    blec.BleakClient = SimClient
