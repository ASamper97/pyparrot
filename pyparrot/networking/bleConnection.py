"""
BLE connection for Parrot Minidrones (Mambo, Swing).

This version uses bleak (https://github.com/hbldh/bleak) instead of bluepy, so it
works on Windows 10/11, Linux (BlueZ) and macOS. The public interface of
BLEConnection is the same as in the original bluepy version, so Minidrone.py and
existing user scripts do not need to change.

How it works:
- A single asyncio event loop runs in a background thread and is shared by every
  BLEConnection. This lets several drones be connected and commanded at once
  (swarm use) from ordinary, blocking Python code.
- BLE notifications from the drone are queued by the event loop and processed in
  the caller's thread inside smart_sleep(), exactly like bluepy's
  waitForNotifications() did. Always use smart_sleep() instead of time.sleep()
  so sensor data and acks keep flowing.

Original bluepy version: Amy McGovern. bleak port: ASamper97 fork.
"""
import asyncio
import queue
import struct
import sys
import threading
import time

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

from pyparrot.utils.colorPrint import color_print
from pyparrot.commandsandsensors.DroneSensorParser import get_data_format_and_size

# Errors that mean "the BLE link failed" and are worth a reconnect/retry
_BLE_ERRORS = (BleakError, asyncio.TimeoutError, TimeoutError, OSError, EOFError)

# standard Client Characteristic Configuration Descriptor (used to enable notifications)
_CCCD_UUID_PREFIX = "00002902"


class _BleakLoop:
    """
    One asyncio event loop in a daemon thread, shared by all connections.
    """
    _loop = None
    _thread = None
    _lock = threading.Lock()

    @classmethod
    def get_loop(cls):
        with cls._lock:
            if cls._loop is None:
                cls._loop = asyncio.new_event_loop()
                cls._thread = threading.Thread(target=cls._loop.run_forever,
                                               name="pyparrot-ble-loop", daemon=True)
                cls._thread.start()
            return cls._loop

    @classmethod
    def run(cls, coro, timeout=None):
        """
        Run a coroutine on the shared loop and block until it finishes.
        Must not be called from inside the loop thread (it would deadlock).
        """
        loop = cls.get_loop()
        if threading.current_thread() is cls._thread:
            raise RuntimeError("_BleakLoop.run() called from the BLE loop thread")
        future = asyncio.run_coroutine_threadsafe(coro, loop)
        try:
            return future.result(timeout)
        except Exception:
            future.cancel()
            raise


class BLEConnection:
    def __init__(self, address, minidrone, scan_timeout=20.0):
        """
             Initialize with its BLE address - if you don't know the address, run
             pyparrot/scripts/findMinidrone.py and that will discover it for you.

             :param address: unique address for this minidrone (MAC address on Windows/Linux,
                             CoreBluetooth UUID on macOS)
             :param minidrone: the Minidrone object for this minidrone (needed for callbacks for sensors)
             :param scan_timeout: seconds to look for the drone before giving up on a connection attempt
             """
        self.address = address
        self.minidrone = minidrone
        self.scan_timeout = scan_timeout

        # bleak client (created on connect)
        self.drone_connection = None
        self._connected = False
        self._closing = False
        self.last_error = None
        # optional callback(event, detail) to report link drops / reconnections to the application
        self.on_event = None

        # notifications received by the BLE loop, processed in smart_sleep
        self._notification_queue = queue.Queue()

        # the following UUID segments come from the Minidrone and from the documenation at
        # http://forum.developer.parrot.com/t/minidrone-characteristics-uuid/4686/3
        # the 3rd and 4th bytes are used to identify the service
        self.service_uuids = {
            'fa00': 'ARCOMMAND_SENDING_SERVICE',
            'fb00': 'ARCOMMAND_RECEIVING_SERVICE',
            'fc00': 'PERFORMANCE_COUNTER_SERVICE',
            'fd21': 'NORMAL_BLE_FTP_SERVICE',
            'fd51': 'UPDATE_BLE_FTP',
            'fe00': 'UPDATE_RFCOMM_SERVICE',
            '1800': 'Device Info',
            '1801': 'unknown',
        }
        # the following characteristic UUID segments come from the documentation at
        # http://forum.developer.parrot.com/t/minidrone-characteristics-uuid/4686/3
        # the 4th bytes are used to identify the characteristic
        # the usage of the channels are also documented here
        # http://forum.developer.parrot.com/t/ble-characteristics-of-minidrones/5912/2
        self.characteristic_send_uuids = {
            '0a': 'SEND_NO_ACK',  # not-ack commandsandsensors (PCMD only)
            '0b': 'SEND_WITH_ACK',  # ack commandsandsensors (all piloting commandsandsensors)
            '0c': 'SEND_HIGH_PRIORITY',  # emergency commandsandsensors
            '1e': 'ACK_COMMAND'  # ack for data sent on 0e
        }

        # counters for each packet (required as part of the packet)
        self.characteristic_send_counter = {
            'SEND_NO_ACK': 0,
            'SEND_WITH_ACK': 0,
            'SEND_HIGH_PRIORITY': 0,
            'ACK_COMMAND': 0,
            'RECEIVE_WITH_ACK': 0
        }

        # the following characteristic UUID segments come from the documentation at
        # http://forum.developer.parrot.com/t/minidrone-characteristics-uuid/4686/3
        # the 4th bytes are used to identify the characteristic
        # the types of commandsandsensors and data coming back are also documented here
        # http://forum.developer.parrot.com/t/ble-characteristics-of-minidrones/5912/2
        self.characteristic_receive_uuids = {
            '0e': 'ACK_DRONE_DATA',  # drone data that needs an ack (needs to be ack on 1e)
            '0f': 'NO_ACK_DRONE_DATA',  # data from drone (including battery and others), no ack
            '1b': 'ACK_COMMAND_SENT',  # ack 0b channel, SEND_WITH_ACK
            '1c': 'ACK_HIGH_PRIORITY',  # ack 0c channel, SEND_HIGH_PRIORITY
        }

        # these are the FTP incoming and outcoming channels
        # the handling characteristic seems to be the one to send commandsandsensors to (per the SDK)
        # information gained from reading ARUTILS_BLEFtp.m in the SDK
        self.characteristic_ftp_uuids = {
            '22': 'NORMAL_FTP_TRANSFERRING',
            '23': 'NORMAL_FTP_GETTING',
            '24': 'NORMAL_FTP_HANDLING',
            '52': 'UPDATE_FTP_TRANSFERRING',
            '53': 'UPDATE_FTP_GETTING',
            '54': 'UPDATE_FTP_HANDLING',
        }

        # characteristics that need notifications switched on (the "magic handshake")
        self.handshake_uuids = ['fb0f', 'fb0e', 'fb1b', 'fb1c', 'fd22', 'fd23', 'fd24', 'fd52', 'fd53', 'fd54']

        # FTP commandsandsensors (obtained via ARUTILS_BLEFtp.m in the SDK)
        self.ftp_commands = {
            "list": "LIS",
            "get": "GET"
        }

        # need to save for communication (but they are initialized in connect)
        self.services = None
        self.send_characteristics = dict()
        self.receive_characteristics = dict()
        self.handshake_characteristics = dict()
        self.ftp_characteristics = dict()

        self.data_types = {
            'ACK': 1,
            'DATA_NO_ACK': 2,
            'LOW_LATENCY_DATA': 3,
            'DATA_WITH_ACK': 4
        }

        # store whether a command was acked
        self.command_received = {
            'SEND_WITH_ACK': False,
            'SEND_HIGH_PRIORITY': False,
            'ACK_COMMAND': False
        }

        # instead of parsing the XML file every time, cache the results
        self.command_tuple_cache = dict()
        self.sensor_tuple_cache = dict()

        # maximum number of times to try a packet before assuming it failed
        self.max_packet_retries = 3

    # ------------------------------------------------------------------
    # connection management
    # ------------------------------------------------------------------

    def connect(self, num_retries):
        """
        Connects to the drone and re-tries in case of failure the specified number of times

        :param: num_retries is the number of times to try

        :return: True if it succeeds and False otherwise
        """
        self._closing = False
        num_retries = max(1, num_retries)
        for try_num in range(1, num_retries + 1):
            try:
                self._connect()
                return True
            except _BLE_ERRORS as e:
                self.last_error = str(e) or e.__class__.__name__
                color_print("connection attempt %d/%d to %s failed: %s" % (try_num, num_retries, self.address, e),
                            "WARN")
                self._close_client_quietly()

        # fall through, return False as something failed
        return False

    def _reconnect(self, num_retries):
        """
        Reconnect to the drone (assumed the BLE link dropped)

        :param: num_retries is the number of times to try

        :return: True if it succeeds and False otherwise
        """
        if self._closing:
            return False

        self._close_client_quietly()
        t0 = time.monotonic()
        for try_num in range(1, max(1, num_retries) + 1):
            try:
                color_print("trying to re-connect to the minidrone at address %s" % self.address, "WARN")
                self._connect()
                self._emit("reconectado", "%.1f s, intento %d" % (time.monotonic() - t0, try_num))
                return True
            except _BLE_ERRORS as e:
                color_print("reconnect attempt %d failed: %s" % (try_num, e), "WARN")
                self._close_client_quietly()

        return False

    def _connect(self):
        """
        Connect to the minidrone to prepare for flying - includes getting the services and characteristics
        for communication and switching on notifications.

        :return: throws an error if the drone connection failed.  Returns void if nothing failed.
        """
        color_print("trying to connect to the minidrone at address %s" % self.address, "INFO")
        # generous timeout: scan + connect + service discovery + handshake
        _BleakLoop.run(self._async_connect(), timeout=self.scan_timeout + 40)
        color_print("connected to %s and notifications enabled" % self.address, "SUCCESS")

    async def _async_connect(self):
        device = await BleakScanner.find_device_by_address(self.address, timeout=self.scan_timeout)
        if device is None:
            raise BleakError("minidrone %s not found (is it on and not connected to a phone?)" % self.address)

        client = await self._async_open_client(device)
        self._connected = True
        color_print("connected!  Asking for services and characteristics", "SUCCESS")

        self.services = client.services
        self.send_characteristics = dict()
        self.receive_characteristics = dict()
        self.handshake_characteristics = dict()
        self.ftp_characteristics = dict()
        receive_channel_by_uuid = dict()

        for s in self.services:
            service_name = self.service_uuids.get(self._get_byte_str_from_uuid(s.uuid, 3, 4))

            for c in s.characteristics:
                char_id = self._get_byte_str_from_uuid(c.uuid, 4, 4)

                # store the characteristics for receive & send
                if service_name == 'ARCOMMAND_RECEIVING_SERVICE':
                    if char_id in self.characteristic_receive_uuids:
                        channel = self.characteristic_receive_uuids[char_id]
                        self.receive_characteristics[channel] = c
                        receive_channel_by_uuid[c.uuid] = channel

                elif service_name == 'ARCOMMAND_SENDING_SERVICE':
                    if char_id in self.characteristic_send_uuids:
                        self.send_characteristics[self.characteristic_send_uuids[char_id]] = c

                elif service_name in ('UPDATE_BLE_FTP', 'NORMAL_BLE_FTP_SERVICE'):
                    if char_id in self.characteristic_ftp_uuids:
                        self.ftp_characteristics[self.characteristic_ftp_uuids[char_id]] = c

                if self._get_byte_str_from_uuid(c.uuid, 3, 4) in self.handshake_uuids:
                    self.handshake_characteristics[self._get_byte_str_from_uuid(c.uuid, 3, 4)] = c

        # check that every characteristic we need was found
        missing = [r_id for r_id in self.characteristic_receive_uuids.values() if r_id not in self.receive_characteristics]
        missing += [s_id for s_id in self.characteristic_send_uuids.values() if s_id not in self.send_characteristics]
        missing += [f_id for f_id in self.characteristic_ftp_uuids.values() if f_id not in self.ftp_characteristics]
        missing += [h_id for h_id in self.handshake_uuids if h_id not in self.handshake_characteristics]
        if missing:
            raise BleakError("minidrone %s is missing BLE characteristics: %s" % (self.address, ", ".join(missing)))

        await self._async_perform_handshake(receive_channel_by_uuid)

    async def _async_open_client(self, device):
        """
        Open the BLE connection. Parrot minidrones use a *random* BLE address (bluepy needed
        addrType="random" too); on Windows the address type has to be given explicitly or
        WinRT reports "Device ... was not found". Try random first, then public.
        """
        if sys.platform != "win32":
            client = BleakClient(device, disconnected_callback=self._on_disconnect)
            self.drone_connection = client
            await client.connect()
            return client

        last_error = None
        for address_type in ("random", "public"):
            client = BleakClient(device, disconnected_callback=self._on_disconnect,
                                 winrt={"address_type": address_type})
            self.drone_connection = client
            try:
                await client.connect()
                return client
            except BleakError as e:
                last_error = e
                color_print("connect with %s address type failed: %s" % (address_type, e), "WARN")
                try:
                    await client.disconnect()
                except Exception:
                    pass

        # last resort: let bleak find the device by its address on its own
        client = BleakClient(self.address, disconnected_callback=self._on_disconnect, timeout=self.scan_timeout)
        self.drone_connection = client
        try:
            await client.connect()
            return client
        except BleakError as e:
            color_print("connect by address string failed: %s" % e, "WARN")
            raise last_error or e

    async def _async_perform_handshake(self, receive_channel_by_uuid):
        """
        Magic handshake: switch on notifications (write 0x0100 to the CCCD) on the right characteristics.
        This is sort of magic (not in the docs!) but it shows up on the forum here
        http://forum.developer.parrot.com/t/minimal-ble-commandsandsensors-to-send-for-take-off/1686/2

        bluepy needed a raw write to handle + 2; with bleak, start_notify() does the same thing.
        """
        color_print("magic handshake to make the drone listen to our commandsandsensors")
        client = self.drone_connection

        for c in self.handshake_characteristics.values():
            channel = receive_channel_by_uuid.get(c.uuid)
            if channel is not None:
                callback = self._make_notification_callback(channel)
            else:
                # FTP channels: the drone wants them enabled but we don't use the data
                callback = self._ignore_notification

            try:
                await client.start_notify(c, callback)
            except _BLE_ERRORS as e:
                if channel is not None:
                    # the command channels are required
                    raise
                # fall back to writing the CCCD directly, like the original code did
                cccd = next((d for d in c.descriptors if d.uuid.lower().startswith(_CCCD_UUID_PREFIX)), None)
                if cccd is None:
                    color_print("could not enable notifications on %s: %s" % (c.uuid, e), "WARN")
                    continue
                await client.write_gatt_descriptor(cccd.handle, struct.pack("<BB", 1, 0))

    def _make_notification_callback(self, channel):
        # runs in the BLE loop thread: only queue the data, process it in smart_sleep
        def _callback(_sender, data):
            self._notification_queue.put((channel, bytes(data)))
        return _callback

    @staticmethod
    def _ignore_notification(_sender, _data):
        pass

    def _emit(self, event, detail=""):
        cb = self.on_event
        if cb is not None:
            try:
                cb(event, detail)
            except Exception:
                pass

    def _on_disconnect(self, client):
        # runs in the BLE loop thread; ignore callbacks from an old client after a reconnect
        if client is not self.drone_connection:
            return
        self._connected = False
        if not self._closing:
            self._emit("enlace_perdido")
        if not self._closing:
            color_print("BLE link to %s dropped" % self.address, "WARN")

    def _close_client_quietly(self):
        client = self.drone_connection
        self._connected = False
        self.drone_connection = None
        if client is None:
            return
        try:
            _BleakLoop.run(client.disconnect(), timeout=10)
        except Exception:
            pass

    def disconnect(self):
        """
        Disconnect the BLE connection.  Always call this at the end of your programs to
        cleanly disconnect.

        :return: void
        """
        self._closing = True
        self._close_client_quietly()

    def is_connected(self):
        """
        :return: True if the BLE link is currently up
        """
        return self._connected and self.drone_connection is not None and self.drone_connection.is_connected

    # ------------------------------------------------------------------
    # notifications
    # ------------------------------------------------------------------

    def _process_notification(self, channel, data):
        """
        Handle one BLE notification (was MinidroneDelegate.handleNotification in the bluepy version)
        """
        (packet_type, packet_seq_num) = struct.unpack('<BB', data[0:2])
        raw_data = data[2:]

        if channel == 'ACK_DRONE_DATA':
            # data received from drone (needs to be ack on 1e)
            self.minidrone.update_sensors(packet_type, None, packet_seq_num, raw_data, ack=True)
        elif channel == 'NO_ACK_DRONE_DATA':
            # data from drone (including battery and others), no ack
            self.minidrone.update_sensors(packet_type, None, packet_seq_num, raw_data, ack=False)
        elif channel == 'ACK_COMMAND_SENT':
            # ack 0b channel, SEND_WITH_ACK
            self._set_command_received('SEND_WITH_ACK', True)
        elif channel == 'ACK_HIGH_PRIORITY':
            # ack 0c channel, SEND_HIGH_PRIORITY
            self._set_command_received('SEND_HIGH_PRIORITY', True)
        else:
            color_print("unknown channel %s sending data " % channel, "ERROR")

    def _wait_for_notifications(self, timeout):
        """
        Process queued notifications, waiting up to timeout seconds for the first one.
        Equivalent of bluepy's Peripheral.waitForNotifications().

        :return: True if at least one notification was processed
        """
        try:
            channel, data = self._notification_queue.get(timeout=timeout) if timeout > 0 \
                else self._notification_queue.get_nowait()
        except queue.Empty:
            return False

        self._process_notification(channel, data)
        # drain anything else that is already waiting
        while True:
            try:
                channel, data = self._notification_queue.get_nowait()
            except queue.Empty:
                return True
            self._process_notification(channel, data)

    def smart_sleep(self, timeout):
        """
        Sleeps the requested number of seconds but wakes up for notifications

        Note: NEVER use regular time.sleep!  It is a blocking sleep and sensor data and acks will
        not be processed while it runs.  Always use smart_sleep instead!

        :param timeout: number of seconds to sleep
        :return:
        """
        end_time = time.monotonic() + timeout

        while True:
            remaining = end_time - time.monotonic()
            try:
                self._wait_for_notifications(min(0.1, max(0.0, remaining)))
            except Exception as e:
                color_print("error while processing a notification: %s" % e, "ERROR")

            if not self._closing and not self._connected:
                color_print("reconnecting to wait", "WARN")
                self._reconnect(3)

            if time.monotonic() >= end_time:
                break

    # ------------------------------------------------------------------
    # sending (packet formats unchanged from the bluepy version)
    # ------------------------------------------------------------------

    def _get_byte_str_from_uuid(self, uuid, byte_start, byte_end):
        """
        Extract the specified byte string from the UUID.  This is an ugly hack
        but it was necessary because of the way the UUID object is represented and the documentation
        on the byte strings from Parrot.  You give it the starting byte (counting from 1 since
        that is how their docs count) and the ending byte and it returns that as a string extracted
        from the UUID.  It is assumed it happens before the first - in the UUID.

        :param uuid: UUID (string or object with a string form)
        :param byte_start: starting byte (counting from 1)
        :param byte_end: ending byte (counting from 1)
        :return: string with the requested bytes (to be used as a key in the lookup tables for services)
        """
        uuid_str = ("%s" % uuid).lower()
        idx_start = 2 * (byte_start - 1)
        idx_end = 2 * (byte_end)

        my_hex_str = uuid_str[idx_start:idx_end]
        return my_hex_str

    def send_turn_command(self, command_tuple, degrees):
        """
        Build the packet for turning and send it

        :param command_tuple: command tuple from the parser
        :param degrees: how many degrees to turn
        :return: True if the command was sent and False otherwise
        """
        self.characteristic_send_counter['SEND_WITH_ACK'] = (self.characteristic_send_counter['SEND_WITH_ACK'] + 1) % 256

        packet = struct.pack("<BBBBHh", self.data_types['DATA_WITH_ACK'],
                             self.characteristic_send_counter['SEND_WITH_ACK'],
                             command_tuple[0], command_tuple[1], command_tuple[2],
                             degrees)

        return self.send_command_packet_ack(packet)

    def send_auto_takeoff_command(self, command_tuple):
        """
        Build the packet for auto takeoff and send it

        :param command_tuple: command tuple from the parser
        :return: True if the command was sent and False otherwise
        """
        self.characteristic_send_counter['SEND_WITH_ACK'] = (self.characteristic_send_counter['SEND_WITH_ACK'] + 1) % 256
        packet = struct.pack("<BBBBHB", self.data_types['DATA_WITH_ACK'],
                             self.characteristic_send_counter['SEND_WITH_ACK'],
                             command_tuple[0], command_tuple[1], command_tuple[2],
                             1)

        return self.send_command_packet_ack(packet)

    def send_command_packet_ack(self, packet):
        """
        Sends the actual packet on the ack channel.  Internal function only.

        :param packet: packet constructed according to the command rules (variable size, constructed elsewhere)
        :return: True if the command was sent and False otherwise
        """
        try_num = 0
        self._set_command_received('SEND_WITH_ACK', False)
        while (try_num < self.max_packet_retries and not self.command_received['SEND_WITH_ACK']):
            color_print("sending command packet on try %d" % try_num, 2)
            self._safe_ble_write(characteristic=self.send_characteristics['SEND_WITH_ACK'], packet=packet)
            try_num += 1
            color_print("sleeping for a notification", 2)
            # wait up to 0.5 s for the ack, but return as soon as it arrives
            # (the original always slept the full 0.5 s, delaying every command, landing included)
            deadline = time.monotonic() + 0.5
            while not self.command_received['SEND_WITH_ACK'] and time.monotonic() < deadline:
                self.smart_sleep(0.02)

        return self.command_received['SEND_WITH_ACK']

    def send_single_pcmd_command(self, command_tuple, roll, pitch, yaw, vertical_movement):
        """
        Send a single PCMD command with the specified roll, pitch, and yaw.  Note
        this will not make that command run forever.  Instead it sends ONCE.  This can be used
        in a loop (in your agent) that makes more smooth control than using the duration option.

        :param command_tuple: command tuple per the parser
        :param roll:
        :param pitch:
        :param yaw:
        :param vertical_movement:
        """

        self.characteristic_send_counter['SEND_NO_ACK'] = (self.characteristic_send_counter['SEND_NO_ACK'] + 1) % 256
        packet = struct.pack("<BBBBHBbbbbI", self.data_types['DATA_NO_ACK'],
                             self.characteristic_send_counter['SEND_NO_ACK'],
                             command_tuple[0], command_tuple[1], command_tuple[2],
                             1, int(roll), int(pitch), int(yaw), int(vertical_movement), 0)

        self._safe_ble_write(characteristic=self.send_characteristics['SEND_NO_ACK'], packet=packet)

    def send_pcmd_idle(self, command_tuple):
        """
        PCMD with flag 0 and all axes at 0: 'no piloting input'. The drone keeps its own hover/position
        hold. The official apps stream this continuously; sending it periodically keeps the BLE link busy
        (keep-alive) without moving the drone.
        """
        self.characteristic_send_counter['SEND_NO_ACK'] = (self.characteristic_send_counter['SEND_NO_ACK'] + 1) % 256
        packet = struct.pack("<BBBBHBbbbbI", self.data_types['DATA_NO_ACK'],
                             self.characteristic_send_counter['SEND_NO_ACK'],
                             command_tuple[0], command_tuple[1], command_tuple[2],
                             0, 0, 0, 0, 0, 0)
        return self._safe_ble_write(characteristic=self.send_characteristics['SEND_NO_ACK'], packet=packet,
                                    max_reconnects=0)

    def send_pcmd_command(self, command_tuple, roll, pitch, yaw, vertical_movement, duration):
        """
        Send the PCMD command with the specified roll, pitch, and yaw

        :param command_tuple: command tuple per the parser
        :param roll:
        :param pitch:
        :param yaw:
        :param vertical_movement:
        :param duration:
        """
        start_time = time.monotonic()
        while (time.monotonic() - start_time < duration):
            self.send_single_pcmd_command(command_tuple, roll, pitch, yaw, vertical_movement)
            self.smart_sleep(0.1)

    def send_noparam_command_packet_ack(self, command_tuple):
        """
        Send a command on the ack channel - where all commandsandsensors except PCMD go, per
        http://forum.developer.parrot.com/t/ble-characteristics-of-minidrones/5912/2

        the id of the last command sent (for use in ack) is the send counter (which is incremented before sending)

        Ensures the packet was received or sends it again up to a maximum number of times.

        :param command_tuple: 3 tuple of the command bytes.  0 padded for 4th byte
        :return: True if the command was sent and False otherwise
        """
        self.characteristic_send_counter['SEND_WITH_ACK'] = (self.characteristic_send_counter['SEND_WITH_ACK'] + 1) % 256
        packet = struct.pack("<BBBBH", self.data_types['DATA_WITH_ACK'], self.characteristic_send_counter['SEND_WITH_ACK'],
                             command_tuple[0], command_tuple[1], command_tuple[2])
        return self.send_command_packet_ack(packet)

    def send_enum_command_packet_ack(self, command_tuple, enum_value, usb_id=None):
        """
        Send a command on the ack channel with enum parameters as well (most likely a flip).
        All commandsandsensors except PCMD go on the ack channel per
        http://forum.developer.parrot.com/t/ble-characteristics-of-minidrones/5912/2

        the id of the last command sent (for use in ack) is the send counter (which is incremented before sending)

        :param command_tuple: 3 tuple of the command bytes.  0 padded for 4th byte
        :param enum_value: the enum index
        :return: nothing
        """
        self.characteristic_send_counter['SEND_WITH_ACK'] = (self.characteristic_send_counter['SEND_WITH_ACK'] + 1) % 256
        if (usb_id is None):
            packet = struct.pack("<BBBBBBI", self.data_types['DATA_WITH_ACK'], self.characteristic_send_counter['SEND_WITH_ACK'],
                                 command_tuple[0], command_tuple[1], command_tuple[2], 0,
                                 enum_value)
        else:
            color_print((self.data_types['DATA_WITH_ACK'], self.characteristic_send_counter['SEND_WITH_ACK'],
                         command_tuple[0], command_tuple[1], command_tuple[2], 0, usb_id, enum_value), 1)
            packet = struct.pack("<BBBBHBI", self.data_types['DATA_WITH_ACK'], self.characteristic_send_counter['SEND_WITH_ACK'],
                                 command_tuple[0], command_tuple[1], command_tuple[2],
                                 usb_id, enum_value)
        return self.send_command_packet_ack(packet)

    def send_param_command_packet(self, command_tuple, param_tuple=None, param_type_tuple=0, ack=True):
        """
        Send a command packet with parameters. Ack channel is optional for future flexibility,
        but currently commands are always send over the Ack channel so it defaults to True.

        Contributed by awm102 on github.  Edited by Amy McGovern to work for BLE commands also.

        :param: command_tuple: the command tuple derived from command_parser.get_command_tuple()
        :param: param_tuple (optional): the parameter values to be sent (can be found in the XML files)
        :param: param_size_tuple (optional): a tuple of strings representing the data type of the parameters
        e.g. u8, float etc. (can be found in the XML files)
        :param: ack (optional): allows ack to be turned off if required
        :return:
        """
        # Create lists to store the number of bytes and pack chars needed for parameters
        # Default them to zero so that if no params are provided the packet size is correct
        num_params = len(param_tuple) if param_tuple is not None else 0
        param_size_list = [0] * num_params
        pack_char_list = [0] * num_params

        if param_tuple is not None:
            # Fetch the parameter sizes. By looping over the param_tuple we only get the data
            # for requested parameters so a mismatch in params and types does not matter
            for i, param in enumerate(param_tuple):
                pack_char_list[i], param_size_list[i] = get_data_format_and_size(param, param_type_tuple[i])

        if ack:
            ack_string = 'SEND_WITH_ACK'
            data_ack_string = 'DATA_WITH_ACK'
        else:
            ack_string = 'SEND_NO_ACK'
            data_ack_string = 'DATA_NO_ACK'

        # Construct the base packet
        self.characteristic_send_counter['SEND_WITH_ACK'] = (self.characteristic_send_counter['SEND_WITH_ACK'] + 1) % 256

        # TODO:  Amy changed this to match the BLE packet structure but needs to fully test it
        packet = struct.pack("<BBBBH", self.data_types[data_ack_string],
                             self.characteristic_send_counter[ack_string],
                             command_tuple[0], command_tuple[1], command_tuple[2])

        if param_tuple is not None:
            # Add in the parameter values based on their sizes
            for i, param in enumerate(param_tuple):
                packet += struct.pack(pack_char_list[i], param)

        # TODO: Fix this to not go with ack always
        return self.send_command_packet_ack(packet)

    def _set_command_received(self, channel, val):
        """
        Set the command received on the specified channel to the specified value (used for acks)

        :param channel: channel
        :param val: True or False
        :return:
        """
        self.command_received[channel] = val

    def _safe_ble_write(self, characteristic, packet, max_reconnects=3):
        """
        Write to the specified BLE characteristic, reconnecting if the link dropped.

        Unlike the bluepy version (which retried forever) this gives up after max_reconnects
        failed reconnections, so one dead drone cannot freeze a whole swarm script.

        :param characteristic: bleak characteristic (only its UUID is used, so it stays valid across reconnects)
        :param packet: bytes to send
        :return: True if the packet was written, False otherwise
        """
        char_uuid = characteristic.uuid
        # the minidrone channels are write-without-response
        with_response = "write-without-response" not in characteristic.properties

        reconnects = 0
        while not self._closing:
            try:
                if self.drone_connection is None or not self._connected:
                    raise BleakError("not connected")
                _BleakLoop.run(self.drone_connection.write_gatt_char(char_uuid, packet, response=with_response),
                               timeout=5)
                return True
            except _BLE_ERRORS as e:
                if reconnects >= max_reconnects:
                    color_print("giving up writing to %s after %d reconnects: %s" % (self.address, reconnects, e),
                                "ERROR")
                    return False
                color_print("reconnecting to send packet (%s)" % e, "WARN")
                reconnects += 1
                self._reconnect(3)

        return False

    def ack_packet(self, buffer_id, packet_id):
        """
        Ack the packet id specified by the argument on the ACK_COMMAND channel

        :param packet_id: the packet id to ack
        :return: nothing
        """
        self.characteristic_send_counter['ACK_COMMAND'] = (self.characteristic_send_counter['ACK_COMMAND'] + 1) % 256
        packet = struct.pack("<BBB", self.data_types['ACK'], self.characteristic_send_counter['ACK_COMMAND'],
                             packet_id)

        self._safe_ble_write(characteristic=self.send_characteristics['ACK_COMMAND'], packet=packet)
