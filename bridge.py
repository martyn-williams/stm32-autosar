# Runs in Renode's IronPython monitor.
import socket
import threading
import time
import os
from collections import deque
from System import Action, Array, Byte, Convert, UInt32, UInt64
from System.IO import File
from Antmicro.Renode.Core.CAN import CANMessageFrame
from Antmicro.Renode.Core import EmulationManager
from Antmicro.Renode.Time import TimeInterval

# The Fls and Eep ranges of src/Storage.c, including their signature words.
NVM_BASE = 0x60000000
NVM_SIZE = 0x5004
NVM_FLS_SIGNATURE_OFFSET = 0x2000

# Time one frame occupies the simulated bus, about an 8-byte frame at 500 kbit/s.
CAN_FRAME_TIME_US = 250
# Ten bits at 19200 baud.
LIN_BYTE_TIME_US = 521

LIN_SYNC = 0x55
LIN_MASTER_REQUEST = 0x3C
LIN_SLAVE_RESPONSE = 0x3D

def lin_checksum(data):
    total = 0
    for value in data:
        total += value
        if total > 0xFF:
            total -= 0xFF
    return ~total & 0xFF

class LinSlave(object):
    """The node with NAD 5 on lin1: LIN transport protocol and a few UDS services.

    Renode's UART has no break, so a frame starts at the sync byte. Everything runs on the CPU thread
    from the UART transmit callback, which makes it safe to write to the UART's receive FIFO.
    """
    WAIT_SYNC, WAIT_PID, WAIT_DATA = range(3)
    PENDING_ROUTINE = [0x31, 0x01, 0xFF, 0x00]
    PENDING_POLLS = 4

    def __init__(self, usart, publish):
        self.usart = usart
        self.publish = publish
        self.nad = 5        # the NAD this node listens to
        self.reply_nad = 5  # the NAD it puts into its responses
        self.state = self.WAIT_SYNC
        self.data = []
        self.request = []
        self.request_size = 0
        self.sequence = 0
        self.responses = []
        self.pending_polls = 0
        self.stored = [0x5A] * 8
        self.bytes_seen = 0
        self.frames_bad = 0
        self.requests_served = 0
        self.frames_answered = 0
        usart.CharReceived += self.on_byte

    def on_byte(self, value):
        value = int(value)
        self.bytes_seen += 1
        if self.state == self.WAIT_SYNC:
            if value == LIN_SYNC:
                self.state = self.WAIT_PID
        elif self.state == self.WAIT_PID:
            self.state = self.WAIT_SYNC
            if value & 0x3F == LIN_MASTER_REQUEST:
                self.data = []
                self.state = self.WAIT_DATA
            elif value & 0x3F == LIN_SLAVE_RESPONSE:
                self.respond()
        else:
            self.data.append(value)
            if len(self.data) == 9:
                self.state = self.WAIT_SYNC
                if lin_checksum(self.data[:8]) == self.data[8]:
                    self.publish("lin1", LIN_MASTER_REQUEST, self.data[:8])
                    self.receive(self.data[:8])
                else:
                    self.frames_bad += 1

    def respond(self):
        if self.pending_polls:
            self.pending_polls -= 1
            if not self.pending_polls:
                self.send_sdu([0x71] + self.PENDING_ROUTINE[1:])
        if not self.responses:
            self.publish("lin1", LIN_SLAVE_RESPONSE, [])
            return
        frame = self.responses.pop(0)
        self.frames_answered += 1
        self.send_byte(frame + [lin_checksum(frame)])
        self.publish("lin1", LIN_SLAVE_RESPONSE, frame)

    def send_byte(self, remaining):
        # A byte at a time at the bus speed, as a real node does: this runs inside the UART's transmit
        # callback, and a UART does not have to take a burst of bytes, or any during its own transmit.
        def write(_):
            self.usart.WriteChar(Byte(remaining[0]))
            if len(remaining) > 1:
                self.send_byte(remaining[1:])
        monitor.Machine.ScheduleAction(TimeInterval.FromMicroseconds(LIN_BYTE_TIME_US), Action[TimeInterval](write))

    def receive(self, frame):
        if frame[0] != self.nad:
            return
        kind = frame[1] >> 4
        if kind == 0:
            self.request = frame[2:2 + (frame[1] & 15)]
            self.request_size = len(self.request)
        elif kind == 1:
            self.request_size = ((frame[1] & 15) << 8) | frame[2]
            self.request = frame[3:8]
            self.sequence = 1
            return
        elif kind == 2 and (frame[1] & 15) == self.sequence % 16 and self.request_size:
            self.sequence += 1
            self.request += frame[2:8]
            if len(self.request) < self.request_size:
                return
            self.request = self.request[:self.request_size]
        else:
            self.request_size = 0
            return
        self.request_size = 0
        self.serve(self.request)

    def serve(self, request):
        self.requests_served += 1
        sid = request[0]
        did = request[1:3]
        if sid == 0x3E and len(request) == 2:
            if request[1] & 0x80 == 0:
                self.send_sdu([0x7E, request[1]])
        elif sid == 0x10 and len(request) == 2 and request[1] in (1, 2, 3):
            self.send_sdu([0x50, request[1], 0x00, 0x32, 0x01, 0xF4])
        elif sid == 0x22 and did == [0xF1, 0x90]:
            self.send_sdu([0x62] + did + [ord(c) for c in "LIN-SLAVE-NAD-05"])
        elif sid == 0x22 and did == [0xF1, 0x98]:
            self.send_sdu([0x62] + did + self.stored)
        elif sid == 0x2E and did == [0xF1, 0x98] and len(request) > 3:
            self.stored = request[3:]
            self.send_sdu([0x6E] + did)
        elif request == self.PENDING_ROUTINE:
            self.send_sdu([0x7F, sid, 0x78])
            self.pending_polls = self.PENDING_POLLS
        else:
            self.send_sdu([0x7F, sid, 0x11])

    def send_sdu(self, sdu):
        nad = self.reply_nad
        if len(sdu) <= 6:
            self.responses.append(self.pad([nad, len(sdu)] + sdu))
            return
        self.responses.append([nad, 0x10 | (len(sdu) >> 8), len(sdu) & 0xFF] + sdu[:5])
        sequence = 1
        for offset in range(5, len(sdu), 6):
            self.responses.append(self.pad([nad, 0x20 | (sequence % 16)] + sdu[offset:offset + 6]))
            sequence += 1

    @staticmethod
    def pad(frame):
        return frame + [0xFF] * (8 - len(frame))

def start_nvm(path):
    """fsmcBank1 is RAM in Renode, so mirror the simulated NV memory to a file on the host."""
    bus = monitor.Machine.SystemBus
    base = UInt64(NVM_BASE)
    lock = threading.Lock()
    saved = [None]
    failed = [False]

    if File.Exists(path):
        image = File.ReadAllBytes(path)
        if image.Length == NVM_SIZE:
            bus.WriteBytes(image, base)
            saved[0] = Convert.ToBase64String(image)
        else:
            print("Ignoring %s: expected %d bytes, found %d" % (path, NVM_SIZE, image.Length))

    def flush():
        with lock:
            image = bus.ReadBytes(base, NVM_SIZE)
            state = Convert.ToBase64String(image)
            # Nothing worth saving until the firmware has formatted the memory (Storage.c).
            if state == saved[0] or image[NVM_FLS_SIGNATURE_OFFSET] == 0:
                return
            temporary = path + ".tmp"
            try:
                File.WriteAllBytes(temporary, image)
                if File.Exists(path):
                    File.Replace(temporary, path, None)
                else:
                    File.Move(temporary, path)
            except Exception as error: # CAN traffic must survive a host file problem
                if not failed[0]:
                    print("Cannot save %s, NV memory will be lost on exit: %s" % (path, error))
                failed[0] = True
            else:
                failed[0] = False
            saved[0] = state

    def poll():
        while True:
            time.sleep(0.2)
            flush()

    t = threading.Thread(target=poll)
    t.daemon = True
    t.start()
    return flush

def mc_startBridge(nvm_path):
    port = int(os.environ.get("STM_AUTOSAR_BRIDGE_PORT", "29537"))
    controllers = dict((name, monitor.Machine["sysbus." + name]) for name in ("can1", "can2", "can3"))
    clients = {"can1": set(), "can2": set(), "can3": set(), "lin1": set()}
    lock = threading.RLock()
    flush_nvm = start_nvm(os.environ.get("STM_AUTOSAR_NVM_FILE", str(nvm_path)))

    def publish(bus, frame, sender=None):
        publish_bytes(bus, frame.Id, frame.Data, sender)

    def publish_bytes(bus, ident, payload, sender=None):
        data = "".join("%02X" % b for b in payload)
        line = "< frame %X %.6f %s >" % (ident, time.time(), data)
        with lock:
            for peer in list(clients[bus]):
                if peer is sender:
                    # a frame this client sent is not echoed back to it: on a real
                    # bus the transmitter does not receive its own frame. Without
                    # this, SavvyCAN's CAN Bridge (can1<->can2) loops: every
                    # forwarded frame comes back as a "received" frame and gets
                    # forwarded again, endlessly.
                    continue
                try:
                    peer.sendall(line)
                except socket.error:
                    clients[bus].discard(peer)

    # NV memory reaches the disk before the frame reporting it is seen by any tester.
    def watch_tx(bus):
        def sent(frame):
            flush_nvm()
            publish(bus, frame)
        controllers[bus].FrameSent += sent

    for name in controllers:
        watch_tx(name)

    lin_slave = LinSlave(monitor.Machine["sysbus.usart2"], publish_bytes)

    # There is no LED to look at in a simulation: show what the pin does in this terminal.
    def led_changed(_, state):
        print("[%s] LIN LED %s" % (time.strftime("%H:%M:%S"), "ON  - UDS request forwarded to lin1" if state else "OFF"))
    monitor.Machine["sysbus.gpioPortD.linLed"].StateChanged += led_changed

    # STMCAN's RX FIFO is not thread safe and holds three frames, so frames from the sockets must not
    # be handed over directly: they enter the controller one at a time, from the machine's own time.
    incoming = dict((name, deque()) for name in controllers)
    delivering = dict((name, False) for name in controllers)
    delivered = dict((name, 0) for name in controllers)
    incoming_lock = threading.Lock()

    def schedule_delivery(bus):
        action = Action[TimeInterval](lambda _: deliver(bus))
        monitor.Machine.ScheduleAction(TimeInterval.FromMicroseconds(CAN_FRAME_TIME_US), action)

    # The clock source holds its lock while it runs deliver() and takes it again in ScheduleAction, so
    # ScheduleAction must never be called with incoming_lock held.
    def deliver(bus):
        with incoming_lock:
            frame, sender = incoming[bus].popleft()
            delivering[bus] = more = len(incoming[bus]) > 0
            delivered[bus] += 1
        if more:
            schedule_delivery(bus)
        publish(bus, frame, sender)
        controllers[bus].OnFrameReceived(frame)

    def receive(bus, frame, sender):
        with incoming_lock:
            incoming[bus].append((frame, sender))
            idle = not delivering[bus]
            delivering[bus] = True
        if idle:
            schedule_delivery(bus)

    def serve(peer):
        bus = None
        try:
            peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            peer.sendall("< hi >")
            pending = ""
            while True:
                chunk = peer.recv(4096)
                if not chunk:
                    break
                pending += chunk
                while ">" in pending:
                    item, pending = pending.split(">", 1)
                    fields = item.strip().lstrip("<").split()
                    if fields[:1] == ["open"] and len(fields) == 2 and fields[1] in clients:
                        bus = fields[1]
                        peer.sendall("< ok >")
                    elif fields == ["rawmode"] and bus:
                        peer.sendall("< ok >")
                        with lock:
                            clients[bus].add(peer)
                    elif fields[:1] == ["linslave"] and len(fields) == 3:
                        # Test hook: the NAD the slave listens to and the one it responds with.
                        lin_slave.nad, lin_slave.reply_nad = int(fields[1]), int(fields[2])
                        peer.sendall("< ok >")
                    elif fields == ["status"]:
                        # For verify.py: what happened so far on the simulator side.
                        version = EmulationManager.Instance.VersionString.replace(" ", "_")
                        peer.sendall("< status %s %d %d %d %d %d >" % (version, delivered["can3"], lin_slave.bytes_seen,
                                     lin_slave.frames_bad, lin_slave.requests_served, lin_slave.frames_answered))
                    elif fields[:1] == ["peek"] and len(fields) == 2:
                        value = monitor.Machine.SystemBus.ReadDoubleWord(UInt64(int(fields[1], 16)))
                        peer.sendall("< peek %X >" % value)
                    elif fields[:1] == ["send"] and bus in controllers:
                        ident = int(fields[1], 16)
                        size = int(fields[2])
                        data = [int(x, 16) for x in fields[3:]]
                        if len(data) != size or size > 8:
                            break
                        fid = ident & 0x1fffffff
                        frame = CANMessageFrame(UInt32(fid), Array[Byte](data),
                                                bool(ident & 0x80000000 or fid > 2047), False, False, False)
                        receive(bus, frame, peer)
                if len(pending) > 4096:
                    break
        except (socket.error, ValueError, IndexError):
            pass
        finally:
            with lock:
                if bus:
                    clients[bus].discard(peer)
            peer.close()

    def background(fn, args=()):
        t = threading.Thread(target=fn, args=args)
        t.daemon = True
        t.start()

    listener = socket.socket()
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind(("127.0.0.1", port))
    listener.listen(8)
    def accept():
        while True:
            peer, addr = listener.accept()
            background(serve, (peer,))
    background(accept)
