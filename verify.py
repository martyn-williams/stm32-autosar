"""Exercise both CAN buses through the same socketcand endpoint as SavvyCAN.

Start the simulation (./simulate.command), then run:  python3 verify.py

The serial number of the running simulation is put back when the script ends. The restart tests use
a private Renode instance and NV memory file, so they do not touch the running simulation.

  --skip-restart     leave out the restart tests (they launch ./simulate.command themselves)
  --full-upload      upload the whole firmware image (minutes) instead of samples of it

STM_AUTOSAR_SIM overrides the command used to launch the private Renode instance.
"""
import argparse
import os
import pty
import re
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PORT = int(os.environ.get("STM_AUTOSAR_BRIDGE_PORT", "29537"))
RESTART_PORT = PORT + 1

UDS_PHYSICAL, UDS_FUNCTIONAL, UDS_RESPONSE = 0x7E0, 0x7DF, 0x7E8
GATEWAY_REQUEST, GATEWAY_RESPONSE = 0x501, 0x509
LIN_REQUEST_FRAME, LIN_RESPONSE_FRAME = 0x3C, 0x3D
LIN_NAD = 5
GATEWAY_BUFFER = 1024
GATEWAY_TIMEOUT = 60  # LIN carries 6 bytes per 20 ms of simulated time, and the ECU stays silent meanwhile
DID_VERSION, DID_SERIAL = 0xF189, 0xF18C
EXPECTED_VERSION = b"01.05.00"
DEFAULT_SERIAL = b"0" * 16
DEFAULT, PROGRAMMING, EXTENDED = 0x01, 0x02, 0x03
NRC_SUBFUNCTION = 0x12
NRC_LENGTH = 0x13
NRC_SEQUENCE = 0x24
NRC_RANGE = 0x31
NRC_BLOCK_COUNTER = 0x73
NRC_PENDING = 0x78
NRC_NOT_IN_SESSION = 0x7F
P2_STAR_TIMEOUT = 6  # the ECU announces P2*Server = 5 s after a response-pending NRC


class Bus:
    def __init__(self, name, port=PORT):
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=3)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.pending = bytearray()
        assert self.read() == ["hi"]
        self.write(f"open {name}")
        assert self.read() == ["ok"]
        self.write("rawmode")
        assert self.read() == ["ok"]

    def read(self, timeout=3):
        """Next bridge message, or None once the timeout expires."""
        deadline = time.monotonic() + timeout
        while b">" not in self.pending:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self.sock.settimeout(remaining)
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                return None
            if not chunk:
                raise EOFError()
            self.pending += chunk
        message, _, rest = self.pending.partition(b">")
        self.pending = bytearray(rest)
        return message.decode().strip("< ").split()

    def write(self, command):
        self.sock.sendall(f"< {command} >".encode())

    def send(self, ident, payload):
        payload = payload.ljust(8, bytes([0x55]))
        self.write(f"send {ident:X} {len(payload)} " + payload.hex(" "))

    def frame(self, ident, timeout=3):
        """Next frame with this identifier, or None once the timeout expires."""
        deadline = time.monotonic() + timeout
        while True:
            message = self.read(max(0, deadline - time.monotonic()))
            if message is None:
                return None
            if message[0] == "frame" and int(message[1], 16) == ident:
                return bytes.fromhex(message[3] if len(message) > 3 else "")

    def close(self):
        self.sock.close()


class UdsError(AssertionError):
    pass


class Uds:
    """ISO 15765-2 / ISO 14229 tester on bus0."""

    def __init__(self, bus, physical=UDS_PHYSICAL, response=UDS_RESPONSE):
        self.bus = bus
        self.physical = physical
        self.response = response
        self.timeout = 3

    def _expect_frame(self, timeout=None):
        frame = self.bus.frame(self.response, timeout or self.timeout)
        if frame is None:
            raise UdsError("no response from the ECU")
        return frame

    def _send(self, payload, ident):
        if len(payload) <= 7:
            self.bus.send(ident, bytes([len(payload)]) + payload)
            return
        self.bus.send(ident, bytes([0x10 | (len(payload) >> 8), len(payload) & 255]) + payload[:6])
        control = self._expect_frame()
        assert control[0] == 0x30, f"expected flow control, got {control.hex(' ')}"
        budget = control[1]
        for i, offset in enumerate(range(6, len(payload), 7)):
            if control[1] and i and budget == 0:
                control = self._expect_frame()
                assert control[0] == 0x30, f"expected flow control, got {control.hex(' ')}"
                budget = control[1]
            time.sleep(control[2] / 1000)
            self.bus.send(ident, bytes([0x20 | ((i + 1) % 16)]) + payload[offset:offset + 7])
            budget -= 1

    def _receive(self, timeout=None):
        frame = self._expect_frame(timeout)
        kind = frame[0] >> 4
        if kind == 0:
            return frame[1:1 + frame[0]]
        assert kind == 1, f"expected a first frame, got {frame.hex(' ')}"
        length = ((frame[0] & 15) << 8) | frame[1]
        result = bytearray(frame[2:])
        self.bus.send(self.physical, bytes([0x30, 0, 0]))
        sequence = 1
        while len(result) < length:
            frame = self._expect_frame()
            assert frame[0] == 0x20 | (sequence % 16), f"bad consecutive frame {frame.hex(' ')}"
            result += frame[1:]
            sequence += 1
        return bytes(result[:length])

    def raw(self, payload, ident=None):
        """Send a request and return the final response, skipping response-pending NRCs."""
        self._send(bytes(payload), ident or self.physical)
        timeout = None
        while True:
            response = self._receive(timeout)
            if response[:1] == b"\x7f" and response[2:3] == bytes([NRC_PENDING]):
                timeout = max(self.timeout, P2_STAR_TIMEOUT)
                continue
            return response

    def ok(self, payload, ident=None):
        payload = bytes(payload)
        response = self.raw(payload, ident)
        if response[:1] != bytes([payload[0] + 0x40]):
            raise UdsError(f"{payload[:4].hex(' ')}: expected positive, got {response.hex(' ')}")
        return response[1:]

    def nrc(self, payload, expected, ident=None):
        payload = bytes(payload)
        response = self.raw(payload, ident)
        wanted = bytes([0x7F, payload[0], expected])
        if response != wanted:
            raise UdsError(f"{payload[:4].hex(' ')}: expected {wanted.hex(' ')}, got {response.hex(' ')}")

    def silent(self, payload, ident, window=0.5):
        self._send(bytes(payload), ident)
        frame = self.bus.frame(self.response, timeout=window)
        if frame is not None:
            raise UdsError(f"{bytes(payload).hex(' ')}: expected no response, got {frame.hex(' ')}")

    def session(self, session):
        response = self.ok([0x10, session])
        assert response[0] == session and len(response) == 5, response.hex(" ")
        return response

    def read_did(self, did):
        response = self.ok(struct.pack(">BH", 0x22, did))
        assert response[:2] == struct.pack(">H", did), response.hex(" ")
        return response[2:]

    def write_serial(self, serial):
        response = self.ok(struct.pack(">BH", 0x2E, DID_SERIAL) + serial)
        assert response == struct.pack(">H", DID_SERIAL), response.hex(" ")

    def wait_ready(self, timeout=30):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.bus.send(self.physical, bytes([2, 0x3E, 0]))
            frame = self.bus.frame(self.response, timeout=0.5)
            if frame is not None and frame[1:3] == bytes([0x7E, 0]):
                # Earlier probes may still get answered: those must not look like later responses.
                while self.bus.frame(self.response, timeout=0.5) is not None:
                    pass
                return
        raise UdsError("the ECU did not answer after boot")


def upload_request(address, size, address_format=0x44, data_format=0):
    address_len, size_len = address_format & 15, address_format >> 4
    return (bytes([0x35, data_format, address_format]) +
            (address & (256 ** address_len - 1)).to_bytes(address_len, "big") +
            size.to_bytes(size_len, "big"))


def block_length(response):
    width = response[0] >> 4
    assert len(response) == 1 + width, response.hex(" ")
    return int.from_bytes(response[1:], "big")


def upload(uds, address, size):
    """Run a complete 0x35 / 0x36 / 0x37 sequence and return the data."""
    maximum = block_length(uds.ok(upload_request(address, size)))
    assert maximum > 2, f"maxNumberOfBlockLength {maximum}"
    data = bytearray()
    counter = 1
    while len(data) < size:
        block = uds.ok([0x36, counter])
        assert block[0] == counter, f"block counter {block[0]} != {counter}"
        assert 1 < len(block) and len(block) + 1 <= maximum, f"{len(block)} bytes vs max {maximum}"
        data += block[1:]
        counter = (counter + 1) & 255
    uds.nrc([0x36, counter], NRC_SEQUENCE)  # everything was already transferred
    uds.ok([0x37])
    assert len(data) == size
    return bytes(data)


def firmware_image():
    """Bytes the ELF places in flash, as (start address, contents)."""
    elf = (ROOT / "build/reverse.elf").read_bytes()
    assert elf[:6] == b"\x7fELF\x01\x01", "expected a 32-bit little-endian ELF"
    phoff, = struct.unpack_from("<I", elf, 28)
    phentsize, phnum = struct.unpack_from("<HH", elf, 42)
    segments = []
    for i in range(phnum):
        kind, offset, _, paddr, filesz = struct.unpack_from("<IIIII", elf, phoff + i * phentsize)
        if kind == 1 and filesz and 0x08000000 <= paddr < 0x20000000:
            segments.append((paddr, elf[offset:offset + filesz]))
    segments.sort()
    start = segments[0][0]
    image = bytearray()
    for paddr, data in segments:
        image += bytes(paddr - start - len(image))
        image += data
    return start, bytes(image)


def test_reverse(_uds):
    """Existing service: 0x701 on bus0 comes back reversed on 0x801 on bus1."""
    rx, tx = Bus("can1"), Bus("can2")
    try:
        for length in (1, 7, 8, 20, 120, 4095):
            assert_reverse(rx, tx, length)
    finally:
        rx.close()
        tx.close()


def assert_reverse(rx, tx, length):
    payload = bytes((i * 37 + 255) % 256 for i in range(length))
    if length <= 7:
        rx.send(0x701, bytes([length]) + payload)
        frame = tx.frame(0x801)
        assert frame and frame[0] == length
        result = frame[1:1 + length]
    else:
        rx.send(0x701, bytes([0x10 | (length >> 8), length & 255]) + payload[:6])
        control = rx.frame(0x709)
        assert control and control[0] == 0x30
        for i, offset in enumerate(range(6, length, 7)):
            if i and control[1] and i % control[1] == 0:
                control = rx.frame(0x709)
                assert control and control[0] == 0x30, f"no flow control after {i} CFs of {length}"
            time.sleep(control[2] / 1000)
            rx.send(0x701, bytes([0x20 | ((i + 1) % 16)]) + payload[offset:offset + 7])
        first = tx.frame(0x801)
        assert first and first[:2] == bytes([0x10 | (length >> 8), length & 255])
        result = first[2:]
        tx.send(0x80000809, bytes([0x30, 0, 1]))
        seq = 1
        while len(result) < length:
            frame = tx.frame(0x801)
            assert frame and frame[0] == 0x20 | (seq % 16)
            result += frame[1:]
            seq += 1
        result = result[:length]
    assert result == payload[::-1], (payload, result)


def test_session_control(uds):
    for session in (PROGRAMMING, EXTENDED, DEFAULT):
        response = uds.session(session)
        p2, p2_star = struct.unpack(">HH", response[1:])
        assert (p2, p2_star) == (50, 500), f"P2={p2} P2*={p2_star}"
    uds.nrc([0x10, 0x60], NRC_SUBFUNCTION)
    uds.nrc([0x10], NRC_LENGTH)
    uds.nrc([0x10, DEFAULT, 0], NRC_LENGTH)
    uds.silent([0x10, 0x80 | DEFAULT], UDS_PHYSICAL)  # suppressPosRspMsgIndicationBit


def test_session_timeout(uds):
    """S3 counts in simulated time, which can run slower than the wall clock: measure it first."""
    serial = uds.read_did(DID_SERIAL)
    write_serial = struct.pack(">BH", 0x2E, DID_SERIAL) + serial
    survived = 0
    for idle in (3, 6, 12, 24, 48, 96):
        uds.session(EXTENDED)
        time.sleep(idle)
        response = uds.raw(write_serial)
        if response == bytes([0x7F, 0x2E, NRC_RANGE]):  # back in the default session
            break
        assert response[:1] == b"\x6e", response.hex(" ")
        survived = idle
    else:
        raise UdsError("the extended session never timed out")
    assert survived, f"the extended session timed out within {idle} s"

    # TesterPresent keeps the session alive for longer than the idle time that ended it above.
    uds.session(EXTENDED)
    deadline = time.monotonic() + 1.5 * idle
    while time.monotonic() < deadline:
        time.sleep(0.4 * survived)
        uds.ok([0x3E, 0])
        time.sleep(0.4 * survived)
        uds.silent([0x3E, 0x80], UDS_FUNCTIONAL, window=0.05)
    uds.write_serial(serial)
    uds.session(DEFAULT)


def test_functional_addressing(uds):
    assert uds.ok([0x10, EXTENDED], UDS_FUNCTIONAL)[0] == EXTENDED
    uds.silent([0x3E, 0x80], UDS_FUNCTIONAL)
    uds.silent([0x10, 0x60], UDS_FUNCTIONAL)  # unsupported: functional requests stay silent
    assert uds.ok([0x10, DEFAULT], UDS_FUNCTIONAL)[0] == DEFAULT
    uds.bus.send(UDS_FUNCTIONAL, bytes([0x10, 8, 0x2E, 0xF1, 0x8C, 0, 0, 0]))  # no segmented requests
    assert uds.bus.frame(UDS_RESPONSE, timeout=0.5) is None


def test_read_version(uds):
    for session in (DEFAULT, EXTENDED):
        uds.session(session)
        version = uds.read_did(DID_VERSION)
        assert version == EXPECTED_VERSION, version
    uds.session(DEFAULT)
    uds.nrc([0x22, 0x12, 0x34], NRC_RANGE)
    uds.nrc([0x22, 0xF1], NRC_LENGTH)
    uds.nrc(struct.pack(">BH", 0x2E, DID_VERSION) + EXPECTED_VERSION, NRC_RANGE)  # read only


def test_serial_number(uds):
    first, second = b"VERIFY-SN-000001", b"VERIFY-SN-000002"
    uds.session(EXTENDED)
    uds.write_serial(first)
    assert uds.read_did(DID_SERIAL) == first
    uds.write_serial(second)
    uds.write_serial(second)  # unchanged data is not an error
    assert uds.read_did(DID_SERIAL) == second
    uds.session(DEFAULT)
    assert uds.read_did(DID_SERIAL) == second, "readable in the default session"
    uds.nrc(struct.pack(">BH", 0x2E, DID_SERIAL) + first, NRC_RANGE)  # writing needs extended
    uds.session(PROGRAMMING)
    uds.nrc(struct.pack(">BH", 0x2E, DID_SERIAL) + first, NRC_RANGE)
    uds.session(EXTENDED)
    bad = struct.pack(">BH", 0x2E, DID_SERIAL)
    uds.nrc(bad + first[:-1], NRC_LENGTH)
    uds.nrc(bad + first + b"X", NRC_LENGTH)
    uds.nrc(bad + first[:-1] + b"\x00", NRC_RANGE)  # not printable ASCII
    uds.nrc(struct.pack(">BH", 0x2E, 0x1234) + first, NRC_RANGE)
    assert uds.read_did(DID_SERIAL) == second, "a rejected write must not change the serial"
    uds.session(DEFAULT)


def test_upload(uds, full=False):
    start, image = firmware_image()
    end = start + len(image)
    uds.session(DEFAULT)
    uds.nrc(upload_request(start, 16), NRC_NOT_IN_SESSION)
    uds.nrc([0x36, 1], NRC_NOT_IN_SESSION)
    uds.nrc([0x37], NRC_NOT_IN_SESSION)

    uds.session(EXTENDED)
    assert upload(uds, start, 1600) == image[:1600], "image start differs from the ELF"
    assert upload(uds, end - 700, 700) == image[-700:], "image end differs from the ELF"
    if full:
        assert upload(uds, start, len(image)) == image, "full image differs from the ELF"
    uds.session(PROGRAMMING)
    assert upload(uds, start + 64, 8) == image[64:72], "upload in the programming session"

    uds.session(EXTENDED)
    for address, size in ((start - 4, 16), (end, 1), (end - 4, 5), (0x20000000, 16),
                          (0x60000000, 16), (0xFFFFFFF0, 0x20), (start, 0), (start, 0xFFFFFFFF)):
        uds.nrc(upload_request(address, size), NRC_RANGE)
    uds.nrc(upload_request(start, 16, data_format=0x11), NRC_RANGE)  # no compression/encryption
    uds.nrc([0x35, 0, 0x44, 0x08, 0, 0, 0], NRC_LENGTH)
    uds.nrc([0x35, 0, 0x00, 0x08, 0], NRC_RANGE)

    uds.nrc([0x36, 1], NRC_SEQUENCE)  # no transfer active
    uds.nrc([0x37], NRC_SEQUENCE)

    # maxNumberOfBlockLength must not be truncated by a short memorySize format
    maximum = block_length(uds.ok(upload_request(start, 32, address_format=0x14)))
    assert maximum == 576, f"maxNumberOfBlockLength={maximum}"
    assert uds.ok([0x36, 1])[1:] == image[:32]
    uds.ok([0x37])

    block_length(uds.ok(upload_request(start, 1200)))
    uds.nrc(upload_request(start + 256, 16), NRC_SEQUENCE)  # active: must not be disturbed
    uds.nrc([0x36, 2], NRC_BLOCK_COUNTER)
    uds.nrc([0x36, 1, 0], NRC_LENGTH)
    first = uds.ok([0x36, 1])
    uds.nrc([0x37], NRC_SEQUENCE)  # data is still outstanding
    assert first[1:] == image[:len(first) - 1], "a rejected request changed the active transfer"
    uds.session(EXTENDED)  # a session change aborts the transfer
    uds.nrc([0x36, 2], NRC_SEQUENCE)
    uds.session(DEFAULT)


def test_traffic_mix(uds):
    """Reverse traffic shares bus0 with UDS: neither must disturb the other."""
    rx, tx = Bus("can1"), Bus("can2")
    failures = []

    def reverse():
        try:
            for _ in range(3):
                assert_reverse(rx, tx, 120)
        except BaseException as error:
            failures.append(error)

    thread = threading.Thread(target=reverse)
    thread.start()
    try:
        start, image = firmware_image()
        uds.session(EXTENDED)
        while thread.is_alive():
            assert uds.read_did(DID_VERSION) == EXPECTED_VERSION
            assert upload(uds, start, 300) == image[:300]
    finally:
        thread.join()
        rx.close()
        tx.close()
    if failures:
        raise failures[0]
    uds.session(DEFAULT)


class LinMonitor:
    """Frames seen on lin1 in the background, in bus order."""

    def __init__(self):
        self.bus = Bus("lin1")
        self.frames = []
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            message = self.bus.read(0.1)
            if message and message[0] == "frame":
                data = bytes.fromhex(message[3]) if len(message) > 3 else b""
                self.frames.append((int(message[1], 16), data))

    def take(self, settle=0.2):
        """All frames so far, after giving the last ones time to arrive."""
        time.sleep(settle)
        frames, self.frames = self.frames, []
        return frames

    def wait_polls(self, count, timeout=60):
        """Wait for this many more empty UDS_RESP polls. Counts simulated time, unlike a sleep."""
        deadline = time.monotonic() + timeout
        seen = len(self.frames)
        while time.monotonic() < deadline:
            frames = self.frames[seen:]
            if sum(1 for ident, data in frames if ident == LIN_RESPONSE_FRAME and not data) >= count:
                return
            time.sleep(0.02)
        raise UdsError(f"fewer than {count} UDS_RESP polls on lin1")

    def close(self):
        self.running = False
        self.thread.join()
        self.bus.close()


def lin_sdu(frames):
    """Reassemble one LIN-TP message from (nad, payload) frames, checking NAD and sequence."""
    assert frames, "no LIN frames"
    first = frames[0]
    assert all(frame[0] == LIN_NAD for frame in frames), [frame.hex(" ") for frame in frames]
    if first[1] >> 4 == 0:
        assert len(frames) == 1, [frame.hex(" ") for frame in frames]
        return first[2:2 + (first[1] & 15)]
    assert first[1] >> 4 == 1, first.hex(" ")
    size = ((first[1] & 15) << 8) | first[2]
    sdu = bytearray(first[3:])
    for sequence, frame in enumerate(frames[1:], 1):
        assert frame[1] == 0x20 | (sequence % 16), frame.hex(" ")
        sdu += frame[2:]
    assert len(sdu) >= size, f"{len(sdu)} of {size} bytes"
    return bytes(sdu[:size])


def check_lin_exchange(frames, request, response):
    """UDS_REQ carries the request, then UDS_RESP polls for the response; the schedules never mix."""
    kinds = [ident for ident, _ in frames]
    assert LIN_REQUEST_FRAME in kinds, "the request was not forwarded to LIN"
    start = kinds.index(LIN_REQUEST_FRAME)
    end = len(kinds) - kinds[::-1].index(LIN_REQUEST_FRAME)
    assert all(kind == LIN_RESPONSE_FRAME for kind in kinds[:start]), kinds
    assert all(kind == LIN_REQUEST_FRAME for kind in kinds[start:end]), f"schedules mixed: {kinds}"
    assert all(kind == LIN_RESPONSE_FRAME for kind in kinds[end:]), kinds
    assert end < len(kinds), "no UDS_RESP polling after the request"
    sent = lin_sdu([data for _, data in frames[start:end]])
    assert sent == bytes(request), f"on LIN: {sent.hex(' ')}"
    answered = [data for ident, data in frames[end:] if data]
    assert lin_sdu(answered) == bytes(response), f"from LIN: {lin_sdu(answered).hex(' ')}"


class Gateway:
    """A tester on can3 and a view of lin1."""

    def __enter__(self):
        self.bus = Bus("can3")
        self.uds = Uds(self.bus, GATEWAY_REQUEST, GATEWAY_RESPONSE)
        self.uds.timeout = GATEWAY_TIMEOUT
        self.lin = LinMonitor()
        self.control = Bus("lin1")
        self.settle()
        return self

    def __exit__(self, *_):
        self.slave(LIN_NAD, LIN_NAD)
        self.control.close()
        self.lin.close()
        self.bus.close()

    def slave(self, listens, responds):
        self.control.write(f"linslave {listens} {responds}")
        while self.control.read() != ["ok"]:
            pass  # lin1 frames in front of the answer

    def settle(self):
        """Let anything still in flight end: after a request and a full response, the bus is idle."""
        self.uds.ok([0x3E, 0x00])
        self.lin.wait_polls(3)
        self.lin.take()

    def no_response(self, request, polls=10):
        """The request is forwarded, yet nothing comes back while the slave gets many chances."""
        self.uds._send(bytes(request), GATEWAY_REQUEST)
        self.lin.wait_polls(polls)
        frame = self.bus.frame(GATEWAY_RESPONSE, timeout=0.05)
        assert frame is None, f"unexpected response {frame.hex(' ')}"

    def exchange(self, request, expected):
        self.lin.take()
        response = self.uds.raw(request)
        assert response == bytes(expected), f"on can3: {response.hex(' ')}"
        check_lin_exchange(self.lin.take(), request, expected)


def test_gateway_forwarding(_uds):
    """0x501 on can3 -> NAD 5 on lin1 -> 0x509 on can3, in single and multi frame sizes."""
    with Gateway() as gw:
        gw.lin.take()
        gw.exchange([0x3E, 0x00], [0x7E, 0x00])
        gw.exchange([0x10, 0x03], [0x50, 0x03, 0x00, 0x32, 0x01, 0xF4])
        gw.exchange([0x22, 0xF1, 0x90], b"\x62\xF1\x90LIN-SLAVE-NAD-05")  # multi frame response
        gw.exchange([0x11, 0x01], [0x7F, 0x11, 0x11])  # the slave's own NRC comes through
        # Around the LIN-TP frame sizes, and the largest request and response of the gateway buffers.
        for size in (1, 3, 4, 8, 9, 14, 200, GATEWAY_BUFFER - 3):
            payload = bytes((i * 29 + size) & 0xFF for i in range(size))
            gw.exchange(bytes([0x2E, 0xF1, 0x98]) + payload, [0x6E, 0xF1, 0x98])
            gw.exchange([0x22, 0xF1, 0x98], bytes([0x62, 0xF1, 0x98]) + payload)


def test_gateway_schedules(_uds):
    """The channel changes schedule for each request and keeps working with a silent slave."""
    with Gateway() as gw:
        gw.lin.wait_polls(5)
        frames = gw.lin.take()
        assert all(ident == LIN_RESPONSE_FRAME and not data for ident, data in frames), frames

        # Nothing is listening: the master still gets back from UDS_RESP to UDS_REQ and back.
        gw.slave(6, 6)
        gw.lin.take()
        for _ in range(3):
            gw.no_response([0x3E, 0x00])
            frames = gw.lin.take()
            kinds = [ident for ident, _ in frames]
            assert LIN_REQUEST_FRAME in kinds, f"no switch to UDS_REQ: {kinds}"
            assert kinds[-1] == LIN_RESPONSE_FRAME, f"no switch back to UDS_RESP: {kinds}"
            assert all(not data for ident, data in frames if ident == LIN_RESPONSE_FRAME)

        # A response from any other NAD is not forwarded.
        gw.slave(LIN_NAD, 6)
        gw.no_response([0x3E, 0x00])
        gw.slave(LIN_NAD, LIN_NAD)
        gw.exchange([0x3E, 0x00], [0x7E, 0x00])

        # Response pending: UDS_RESP stays active for the final response, which gets through too.
        gw.lin.take()
        gw.bus.send(GATEWAY_REQUEST, bytes([4, 0x31, 0x01, 0xFF, 0x00]))
        first = gw.bus.frame(GATEWAY_RESPONSE, GATEWAY_TIMEOUT)
        assert first and first[:4] == bytes([3, 0x7F, 0x31, 0x78]), first
        final = gw.bus.frame(GATEWAY_RESPONSE, GATEWAY_TIMEOUT)
        assert final and final[:5] == bytes([4, 0x71, 0x01, 0xFF, 0x00]), final
        frames = gw.lin.take()
        kinds = [ident for ident, _ in frames]
        assert kinds.count(LIN_REQUEST_FRAME) == 1, kinds


def test_gateway_limits(_uds):
    """A request that does not fit, or arrives during a transfer, must not corrupt anything."""
    with Gateway() as gw:
        # Larger than the gateway buffer: refused with flow control overflow, nothing goes to LIN.
        size = GATEWAY_BUFFER + 1
        gw.bus.send(GATEWAY_REQUEST, bytes([0x10 | (size >> 8), size & 255, 0x2E, 0xF1, 0x98, 1, 2, 3]))
        control = gw.bus.frame(GATEWAY_RESPONSE, timeout=GATEWAY_TIMEOUT)
        assert control and control[0] == 0x32, f"expected overflow, got {control}"
        gw.lin.wait_polls(5)
        assert all(ident == LIN_RESPONSE_FRAME for ident, _ in gw.lin.take()), "forwarded to LIN"

        # A request while the previous one is still on LIN: the one in progress stays intact.
        payload = bytes((i * 7 + 3) & 0xFF for i in range(120))
        long_request = bytes([0x2E, 0xF1, 0x98]) + payload
        gw.uds._send(long_request, GATEWAY_REQUEST)
        deadline = time.monotonic() + GATEWAY_TIMEOUT
        while not any(ident == LIN_REQUEST_FRAME for ident, _ in gw.lin.frames):
            assert time.monotonic() < deadline, "the request never reached LIN"
            time.sleep(0.005)
        gw.bus.send(GATEWAY_REQUEST, bytes([2, 0x3E, 0x00]))  # a single frame is dropped
        other = bytes([0x2E, 0xF1, 0x98]) + bytes(60)
        gw.bus.send(GATEWAY_REQUEST, bytes([0x10, len(other)]) + other[:6])
        control = gw.bus.frame(GATEWAY_RESPONSE, timeout=GATEWAY_TIMEOUT)
        assert control and control[0] == 0x32, f"expected overflow while busy, got {control}"
        response = gw.bus.frame(GATEWAY_RESPONSE, timeout=GATEWAY_TIMEOUT)
        assert response and response[:4] == bytes([3, 0x6E, 0xF1, 0x98]), f"got {response}"
        gw.lin.wait_polls(3)
        frames = gw.lin.take()
        sent = [d for ident, d in frames if ident == LIN_REQUEST_FRAME]
        assert lin_sdu(sent) == long_request, "the request on LIN was corrupted"
        assert gw.uds.ok([0x22, 0xF1, 0x98])[2:] == payload, "the slave stored something else"

        # An aborted CAN transfer leaves the gateway usable.
        gw.bus.send(GATEWAY_REQUEST, bytes([0x10, 40, 0x2E, 0xF1, 0x98, 9, 9, 9]))
        control = gw.bus.frame(GATEWAY_RESPONSE, timeout=GATEWAY_TIMEOUT)
        assert control and control[0] == 0x30, f"expected flow control, got {control}"
        gw.lin.wait_polls(100)  # 2 s of simulated time, longer than N_Cr
        gw.exchange([0x3E, 0x00], [0x7E, 0x00])


def test_gateway_isolation(uds):
    """Only 0x501 on can3 reaches lin1, and UDS of this ECU is not reachable from can3."""
    with Gateway() as gw:
        can1 = Bus("can1")
        can2 = Bus("can2")
        try:
            gw.lin.take()
            can1.send(GATEWAY_REQUEST, bytes([2, 0x3E, 0]))
            can2.send(GATEWAY_REQUEST, bytes([2, 0x3E, 0]))
            gw.bus.send(0x502, bytes([2, 0x3E, 0]))
            gw.bus.send(UDS_PHYSICAL, bytes([2, 0x3E, 0]))
            gw.lin.wait_polls(10)
            assert gw.bus.frame(UDS_RESPONSE, timeout=0.05) is None
            assert gw.bus.frame(GATEWAY_RESPONSE, timeout=0.05) is None
            frames = gw.lin.take()
            assert all(ident == LIN_RESPONSE_FRAME and not data for ident, data in frames), frames
            assert uds.ok([0x22, 0xF1, 0x89])[2:] == EXPECTED_VERSION
        finally:
            can1.close()
            can2.close()


def test_all_traffic_together(uds):
    """can1 UDS, the reverse path on can1/can2 and the gateway on can3/lin1 at the same time."""
    rx, tx = Bus("can1"), Bus("can2")
    failures = []

    def reverse():
        try:
            for _ in range(3):
                assert_reverse(rx, tx, 120)
        except BaseException as error:
            failures.append(error)

    def gateway():
        try:
            with Gateway() as gw:
                for size in (20, 100, 300):
                    payload = bytes((i * 13 + size) & 0xFF for i in range(size))
                    gw.uds.ok(bytes([0x2E, 0xF1, 0x98]) + payload)
                    response = gw.uds.ok([0x22, 0xF1, 0x98])
                    assert response[2:] == payload, f"{size} bytes differ"
        except BaseException as error:
            failures.append(error)

    threads = [threading.Thread(target=target) for target in (reverse, gateway)]
    for thread in threads:
        thread.start()
    try:
        start, image = firmware_image()
        uds.session(EXTENDED)
        while any(thread.is_alive() for thread in threads):
            assert uds.read_did(DID_VERSION) == EXPECTED_VERSION
            assert upload(uds, start, 300) == image[:300]
    finally:
        for thread in threads:
            thread.join()
        rx.close()
        tx.close()
    if failures:
        raise failures[0]
    uds.session(DEFAULT)


class PrivateSimulation:
    """A Renode instance of its own, stopped with SIGKILL to model a power cut."""

    def __init__(self, nvm_file):
        self.nvm_file = nvm_file
        self.process = None
        self.output = ""

    def __enter__(self):
        command = os.environ.get("STM_AUTOSAR_SIM", str(ROOT / "simulate.command"))
        env = dict(os.environ, STM_AUTOSAR_BRIDGE_PORT=str(RESTART_PORT),
                   STM_AUTOSAR_NVM_FILE=str(self.nvm_file))
        self.terminal, slave = pty.openpty()  # Renode's --console needs a terminal
        self.process = subprocess.Popen([command], cwd=ROOT, env=env, stdin=slave, stdout=slave,
                                        stderr=slave, start_new_session=True)
        os.close(slave)
        threading.Thread(target=self._drain, args=(self.terminal,), daemon=True).start()
        deadline = time.monotonic() + 120
        while True:
            try:
                self.bus = Bus("can1", RESTART_PORT)
                break
            except OSError:
                if time.monotonic() > deadline or self.process.poll() is not None:
                    self.__exit__()
                    raise UdsError(f"could not start the simulation with {command}")
                time.sleep(0.5)
        self.uds = Uds(self.bus)
        self.uds.wait_ready()
        return self.uds

    def monitor(self, command):
        os.write(self.terminal, command.encode() + b"\n")

    def _drain(self, fd):
        try:
            while True:
                chunk = os.read(fd, 4096)
                if not chunk:
                    break
                self.output += chunk.decode(errors="replace")
        except OSError:
            pass

    def led_lines(self):
        """The LIN LED changes shown in the terminal of ./simulate.command, oldest first."""
        return re.findall(r"LIN LED (ON|OFF)", self.output)

    def __exit__(self, *_):
        try:
            os.killpg(self.process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.process.wait()
        # The port must be free before the next instance starts.
        for _ in range(40):
            try:
                socket.create_connection(("127.0.0.1", RESTART_PORT), timeout=0.2).close()
                time.sleep(0.25)
            except OSError:
                break


def test_lin_led(_uds):
    """One flash in the ./simulate.command terminal per request forwarded to lin1, and only then."""
    def wait_for_changes(count):
        deadline = time.monotonic() + GATEWAY_TIMEOUT
        while len(simulation.led_lines()) < count and time.monotonic() < deadline:
            time.sleep(0.02)

    with tempfile.TemporaryDirectory() as folder:
        simulation = PrivateSimulation(Path(folder) / "nvm.bin")
        with simulation as uds:
            assert uds.read_did(DID_VERSION) == EXPECTED_VERSION  # UDS on can1 goes nowhere near LIN
            assert simulation.led_lines() == [], simulation.led_lines()
            gateway = Uds(Bus("can3", RESTART_PORT), GATEWAY_REQUEST, GATEWAY_RESPONSE)
            gateway.timeout = GATEWAY_TIMEOUT
            for flash in range(1, 4):
                gateway.ok([0x3E, 0x00])
                wait_for_changes(2 * flash)
                assert simulation.led_lines() == ["ON", "OFF"] * flash, simulation.led_lines()
            for _ in range(30):  # the slave keeps being polled, which is not a forwarded request
                uds.ok([0x3E, 0x00])
            assert len(simulation.led_lines()) == 6, simulation.led_lines()


def test_restart(_uds):
    """The serial number survives killing and relaunching Renode, also after Fee bank swaps."""
    with tempfile.TemporaryDirectory() as folder:
        nvm = Path(folder) / "nvm.bin"
        with PrivateSimulation(nvm) as uds:
            assert uds.read_did(DID_SERIAL) == DEFAULT_SERIAL, "blank NV memory gives the default"
            uds.session(EXTENDED)
            uds.write_serial(b"RESTART-TEST-001")
        with PrivateSimulation(nvm) as uds:
            serial = uds.read_did(DID_SERIAL)
            assert serial == b"RESTART-TEST-001", f"after the first restart: {serial}"
            uds.ok([0x10, EXTENDED])
            for i in range(300):  # several times the capacity of one 4 KiB Fee bank
                uds.write_serial(b"RESTART-TEST-%03d" % (i % 1000))
                uds.ok([0x3E, 0])
        simulation = PrivateSimulation(nvm)
        with simulation as uds:
            serial = uds.read_did(DID_SERIAL)
            assert serial == b"RESTART-TEST-299", f"after the bank swaps: {serial}"
            uds.session(EXTENDED)
            simulation.monitor("machine Reset")
            time.sleep(1)
            uds.wait_ready()
            response = uds.raw(struct.pack(">BH", 0x2E, DID_SERIAL) + b"RESTART-TEST-300")
            assert response == bytes([0x7F, 0x2E, NRC_RANGE]), "machine Reset enters default session"
            serial = uds.read_did(DID_SERIAL)
            assert serial == b"RESTART-TEST-299", f"after machine Reset: {serial}"
            gateway = Uds(Bus("can3", RESTART_PORT), GATEWAY_REQUEST, GATEWAY_RESPONSE)
            gateway.timeout = GATEWAY_TIMEOUT
            assert gateway.ok([0x3E, 0x00]) == b"\x00", "gateway after machine Reset"


def elf_symbols(names):
    """Addresses of these symbols in build/reverse.elf; missing ones are left out."""
    elf = (ROOT / "build/reverse.elf").read_bytes()
    shoff, = struct.unpack_from("<I", elf, 32)
    shentsize, shnum = struct.unpack_from("<HH", elf, 46)
    found = {}
    for i in range(shnum):
        fields = struct.unpack_from("<10I", elf, shoff + i * shentsize)
        if fields[1] != 2:  # SHT_SYMTAB
            continue
        strtab_offset = struct.unpack_from("<10I", elf, shoff + fields[6] * shentsize)[4]
        for offset in range(fields[4], fields[4] + fields[5], fields[9]):
            name, value = struct.unpack_from("<II", elf, offset)
            end = elf.index(b"\0", strtab_offset + name)
            text = elf[strtab_offset + name:end].decode()
            if text in names:
                found[text] = value
    return found


class Probe:
    """Asks the bridge about the simulation; gives up when Renode no longer answers."""

    def __init__(self):
        self.bus = Bus("lin1")

    def ask(self, command, reply):
        self.bus.write(command)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            message = self.bus.read(1)
            if message and message[0] == reply:
                return message[1:]
        raise UdsError(f"Renode does not answer {command!r}")

    def peek(self, address):
        return int(self.ask(f"peek {address:X}", "peek")[0], 16)


def diagnose_gateway():
    """Follow one request through the layers and name the first one it does not get past."""
    print("--- gateway diagnosis: one request on can3 ---", flush=True)
    try:
        probe = Probe()
        firmware = {"firmware can3": "canRxFrames", "gateway": "linGwRequests", "lin frames": "linFramesStarted",
                    "fw lin rx bytes": "linRxByteCount", "fw lin rx ok": "linRxOk", "fw lin rx bad": "linRxBad",
                    "fw lin rx timeouts": "linRxTimeouts"}
        names = list(firmware.values()) + ["linRxBytes"]
        symbols = elf_symbols(names)
        missing = [name for name in names if name not in symbols]
        if missing:
            print(f"build/reverse.elf has no {missing}: run ./build.sh and restart ./simulate.command")
            return

        def counters():
            version, *values = probe.ask("status", "status")
            delivered, lin_bytes, bad, served, answered = map(int, values)
            result = {"renode": version.replace("_", " "), "delivered": delivered, "lin bytes": lin_bytes,
                      "slave bad frames": bad, "slave requests": served, "slave answers": answered}
            for key, name in firmware.items():
                # The can3 entry of canRxFrames[] is the third one.
                result[key] = probe.peek(symbols[name] + (8 if name == "canRxFrames" else 0))
            return result

        before = counters()
        can3 = Bus("can3")
        can3.send(GATEWAY_REQUEST, bytes([2, 0x3E, 0x00]))
        response = can3.frame(GATEWAY_RESPONSE, timeout=10)
        time.sleep(1)
        after = counters()
        can3.close()
        print(f"Renode: {after['renode']}")
        change = {key: after[key] - before[key] for key in after if key != "renode"}
        print(f"response on can3: {response.hex(' ') if response else 'none'}")
        print(f"since the request: {change}")
        registers = {"can3 MCR": 0x40003400, "MSR": 0x40003404, "FMR": 0x40003600, "FS1R": 0x4000360C,
                     "FA1R": 0x4000361C, "F0R1": 0x40003640, "F0R2": 0x40003644,
                     "usart2 SR": 0x40004400, "BRR": 0x40004408, "CR1": 0x4000440C, "CR2": 0x40004410}
        print(", ".join(f"{name}={probe.peek(address):08X}" for name, address in registers.items()))
        last = b"".join(struct.pack("<I", probe.peek(symbols["linRxBytes"] + i)) for i in (0, 4, 8))[:9]
        print(f"last LIN response bytes read by the firmware: {last.hex(' ')}")
        if not change["delivered"]:
            print("-> the bridge did not deliver the frame to can3: Renode's clock is not running?")
        elif not change["firmware can3"]:
            print("-> can3 got the frame but the firmware did not: the CAN3 filter or controller")
        elif not change["gateway"]:
            print("-> the firmware got the frame but no request completed: CanIf, CanTp or PduR")
        elif not change["lin frames"]:
            print("-> the request reached the gateway but no LIN frame started: LinIf or its schedules")
        elif not change["lin bytes"]:
            print("-> the driver started LIN frames but no byte came out of USART2")
        elif not change["slave requests"]:
            print("-> LIN bytes reached the slave but it served no request: the slave's LIN parsing")
        elif not change["slave answers"]:
            print("-> the slave served the request but was not asked for the answer: the UDS_RESP schedule")
        elif not change["fw lin rx bytes"]:
            print("-> the slave answered but the firmware read no byte: USART2 receive in this Renode")
        elif not change["fw lin rx ok"]:
            print("-> the firmware read bytes but no valid frame: USART2 loses or changes bytes in this Renode")
        elif not response:
            print("-> the firmware received the LIN response but can3 got nothing: LinTp or the gateway")
        else:
            print("-> this request went through, so the failure depends on what ran before it")
        probe.bus.close()
    except (UdsError, OSError, EOFError, ValueError) as error:
        print(f"-> diagnosis stopped: {error}. Check the ./simulate.command terminal for a fatal error.")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--skip-restart", action="store_true")
    parser.add_argument("--full-upload", action="store_true")
    options = parser.parse_args()

    bus = Bus("can1")
    uds = Uds(bus)
    uds.wait_ready()
    uds.session(DEFAULT)
    version = uds.read_did(DID_VERSION)
    if version != EXPECTED_VERSION:
        print(f"The running firmware is {version.decode()}, this verify.py is for "
              f"{EXPECTED_VERSION.decode()}: run ./build.sh, check that it ends without errors, "
              "and restart ./simulate.command.")
        return 2
    original_serial = uds.read_did(DID_SERIAL)

    tests = [
        ("reverse 0x701 -> 0x801", test_reverse),
        ("session control", test_session_control),
        ("session timeout and tester present", test_session_timeout),
        ("functional addressing", test_functional_addressing),
        ("read version number", test_read_version),
        ("set/get serial number", test_serial_number),
        ("data upload", lambda u: test_upload(u, options.full_upload)),
        ("UDS and reverse traffic together", test_traffic_mix),
        ("can3 to lin1 gateway forwarding", test_gateway_forwarding),
        ("lin1 UDS_REQ/UDS_RESP schedules", test_gateway_schedules),
        ("can3 gateway limits and aborted transfers", test_gateway_limits),
        ("can3 gateway isolation", test_gateway_isolation),
        ("all buses together", test_all_traffic_together),
    ]
    if not options.skip_restart:
        tests.append(("LIN LED flash in the terminal", test_lin_led))
        tests.append(("serial number after Renode restart", test_restart))

    failed = 0
    diagnosed = False
    for name, test in tests:
        started = time.monotonic()
        try:
            test(uds)
            print(f"PASS {name} ({time.monotonic() - started:.1f}s)", flush=True)
        except Exception:
            failed += 1
            print(f"FAIL {name}", flush=True)
            traceback.print_exc()
            if test in (test_gateway_forwarding, test_gateway_schedules) and not diagnosed:
                diagnosed = True
                diagnose_gateway()
            try:  # let the next test start from a known state
                uds.bus.frame(UDS_RESPONSE, timeout=1)
                uds.ok([0x10, DEFAULT])
            except Exception:
                pass

    uds.session(EXTENDED)
    uds.write_serial(original_serial)
    uds.session(DEFAULT)
    bus.close()
    print(f"{len(tests) - failed}/{len(tests)} passed", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
