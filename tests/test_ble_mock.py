"""
Offline tests for the bleak-based BLEConnection: a fake Mambo GATT server stands in for
the real drone, so the connection, handshake, acks, sensors, reconnect and multi-drone
logic can be checked without hardware.

Run with:  python -m pytest tests/test_ble_mock.py -v
"""
import asyncio
import struct
import threading
import time

import pytest

import pyparrot.networking.bleConnection as blec
from pyparrot.Minidrone import Mambo

BASE = "-0800-9191-11e4-012d1540cb8e"


class FakeChar:
    def __init__(self, uuid, properties):
        self.uuid = uuid
        self.properties = properties
        self.descriptors = []
        self.handle = hash(uuid) & 0xFFFF


class FakeService:
    def __init__(self, uuid, chars):
        self.uuid = uuid
        self.characteristics = chars


def build_services():
    def svc(short, char_ids, props):
        return FakeService("9a66%s%s" % (short, BASE),
                           [FakeChar("9a66%s%s%s" % (short[:2], c, BASE), props) for c in char_ids])
    return [
        FakeService("00001800-0000-1000-8000-00805f9b34fb", []),
        FakeService("0000180a-0000-1000-8000-00805f9b34fb", []),   # extra service the original code crashed on
        svc("fa00", ["0a", "0b", "0c", "1e"], ["write-without-response"]),
        svc("fb00", ["0e", "0f", "1b", "1c"], ["notify"]),
        svc("fd21", ["22", "23", "24"], ["notify", "write-without-response"]),
        svc("fd51", ["52", "53", "54"], ["notify", "write-without-response"]),
    ]


class FakeDrone:
    """Behaviour of one fake Mambo."""
    def __init__(self, address):
        self.address = address
        self.writes = []          # (uuid, bytes)
        self.notifiers = {}       # uuid -> callback
        self.connect_count = 0
        self.ack_on_send = True


DRONES = {}


class FakeDevice:
    def __init__(self, address):
        self.address = address


class FakeScanner:
    @staticmethod
    async def find_device_by_address(address, timeout=10.0):
        await asyncio.sleep(0.01)
        return FakeDevice(address) if address in DRONES else None


class FakeClient:
    def __init__(self, device, disconnected_callback=None, **kwargs):
        self.drone = DRONES[device.address]
        self.kwargs = kwargs
        self.disconnected_callback = disconnected_callback
        self.services = build_services()
        self.is_connected = False

    async def connect(self):
        await asyncio.sleep(0.01)
        self.drone.connect_count += 1
        self.drone.client = self
        self.is_connected = True

    async def disconnect(self):
        if self.is_connected:
            self.is_connected = False
            if self.disconnected_callback:
                self.disconnected_callback(self)

    async def start_notify(self, char, callback):
        self.drone.notifiers[char.uuid] = callback

    async def write_gatt_descriptor(self, handle, data):
        pass

    async def write_gatt_char(self, uuid, data, response=None):
        if not self.is_connected:
            raise blec.BleakError("not connected")
        assert response is False, "minidrone channels must be written without response"
        self.drone.writes.append((uuid, bytes(data)))
        # an acked command on fa0b -> the drone acks it on fb1b
        if uuid.startswith("9a66fa0b") and self.drone.ack_on_send:
            seq = data[1]
            cb = self.drone.notifiers["9a66fb1b" + BASE]
            asyncio.get_running_loop().call_later(0.02, cb, None, bytearray(struct.pack("<BBB", 1, 0, seq)))

    # helpers used by the tests (called from the test thread)
    def push(self, char_id, payload):
        cb = self.drone.notifiers["9a66fb%s%s" % (char_id, BASE)]
        blec._BleakLoop.get_loop().call_soon_threadsafe(cb, None, bytearray(payload))

    def drop_link(self):
        def _drop():
            self.is_connected = False
            self.disconnected_callback(self)
        blec._BleakLoop.get_loop().call_soon_threadsafe(_drop)


@pytest.fixture(autouse=True)
def fake_ble(monkeypatch):
    DRONES.clear()
    monkeypatch.setattr(blec, "BleakScanner", FakeScanner)
    monkeypatch.setattr(blec, "BleakClient", FakeClient)
    yield


def add_drone(address):
    DRONES[address] = FakeDrone(address)
    return DRONES[address]


def battery_packet(seq, percent):
    # data with ack (4), seq, project 0 / class 5 / cmd 1 (common.CommonState.BatteryStateChanged), u8
    return struct.pack("<BBBBHB", 4, seq, 0, 5, 1, percent)


def test_connect_and_handshake():
    d = add_drone("AA:00:00:00:00:01")
    m = Mambo("AA:00:00:00:00:01")
    assert m.connect(3)
    # 4 command channels + 6 FTP channels have notifications enabled
    assert len(d.notifiers) == 10
    m.disconnect()
    assert not m.drone_connection.is_connected()


def test_unknown_drone_fails_cleanly():
    m = Mambo("AA:00:00:00:00:99")
    m.drone_connection.scan_timeout = 0.1
    assert m.connect(2) is False


def test_takeoff_is_acked_and_packet_format_unchanged():
    d = add_drone("AA:00:00:00:00:02")
    m = Mambo("AA:00:00:00:00:02")
    assert m.connect(3)
    assert m.takeoff() is True
    uuid, pkt = d.writes[-1]
    assert uuid.startswith("9a66fa0b")
    # type DATA_WITH_ACK, seq, project 2 (minidrone), class 0 (Piloting), cmd 1 (TakeOff)
    assert struct.unpack("<BBBBH", pkt) == (4, 1, 2, 0, 1)
    m.disconnect()


def test_unacked_command_is_retried_then_reported():
    d = add_drone("AA:00:00:00:00:03")
    d.ack_on_send = False
    m = Mambo("AA:00:00:00:00:03")
    assert m.connect(3)
    assert m.land() is False
    assert len([w for w in d.writes if w[0].startswith("9a66fa0b")]) == 3
    m.disconnect()


def test_sensor_notification_updates_state_and_is_acked():
    d = add_drone("AA:00:00:00:00:04")
    m = Mambo("AA:00:00:00:00:04")
    assert m.connect(3)
    d.client.push("0e", battery_packet(7, 42))
    m.smart_sleep(0.3)
    assert m.sensors.battery == 42
    acks = [pkt for uuid, pkt in d.writes if uuid.startswith("9a66fa1e")]
    assert acks and struct.unpack("<BBB", acks[-1])[2] == 7
    m.disconnect()


def test_fly_direct_streams_pcmd_without_ack():
    d = add_drone("AA:00:00:00:00:05")
    m = Mambo("AA:00:00:00:00:05")
    assert m.connect(3)
    t0 = time.monotonic()
    m.fly_direct(roll=10, pitch=-20, yaw=0, vertical_movement=5, duration=0.5)
    assert time.monotonic() - t0 < 1.5
    pcmds = [pkt for uuid, pkt in d.writes if uuid.startswith("9a66fa0a")]
    assert 3 <= len(pcmds) <= 7
    assert struct.unpack("<BBBBHBbbbbI", pcmds[-1])[6:10] == (10, -20, 0, 5)
    m.disconnect()


def test_reconnects_after_link_drop():
    d = add_drone("AA:00:00:00:00:06")
    m = Mambo("AA:00:00:00:00:06")
    assert m.connect(3)
    d.client.drop_link()
    m.smart_sleep(0.3)          # notices the drop and reconnects
    assert d.connect_count == 2
    assert m.takeoff() is True
    m.disconnect()


def test_swarm_of_five_in_parallel_threads():
    addrs = ["AA:00:00:00:01:%02d" % i for i in range(5)]
    for a in addrs:
        add_drone(a)
    results = {}

    def fly(a):
        m = Mambo(a)
        ok = m.connect(3) and m.takeoff()
        m.fly_direct(0, 0, 0, 0, duration=0.3)
        ok = ok and m.land()
        m.disconnect()
        results[a] = ok

    threads = [threading.Thread(target=fly, args=(a,)) for a in addrs]
    t0 = time.monotonic()
    for t in threads:
        t.start()
    for t in threads:
        t.join(10)
    assert all(results.get(a) for a in addrs)
    # run concurrently, not one after the other
    assert time.monotonic() - t0 < 3
    # each drone only received its own commands
    for a in addrs:
        assert any(u.startswith("9a66fa0b") for u, _ in DRONES[a].writes)


def test_windows_uses_random_address_type(monkeypatch):
    # Parrot minidrones use a random BLE address: on Windows it must be passed to WinRT
    monkeypatch.setattr(blec.sys, "platform", "win32")
    d = add_drone("AA:00:00:00:00:07")
    m = Mambo("AA:00:00:00:00:07")
    assert m.connect(3)
    assert d.client.kwargs == {"winrt": {"address_type": "random"}}
    m.disconnect()


def test_acked_command_returns_as_soon_as_ack_arrives():
    add_drone("AA:00:00:00:00:08")
    m = Mambo("AA:00:00:00:00:08")
    assert m.connect(3)
    t0 = time.monotonic()
    assert m.takeoff() is True
    assert time.monotonic() - t0 < 0.3      # the fake drone acks after 20 ms; before it always took 0.5 s
    m.disconnect()


def test_link_drop_and_reconnect_are_reported():
    d = add_drone("AA:00:00:00:00:09")
    m = Mambo("AA:00:00:00:00:09")
    eventos = []
    m.drone_connection.on_event = lambda ev, det: eventos.append(ev)
    assert m.connect(3)
    d.client.drop_link()
    m.smart_sleep(0.4)
    assert eventos[:2] == ["enlace_perdido", "reconectado"]
    m.disconnect()
