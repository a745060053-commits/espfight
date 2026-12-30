"""Bridge fresh MARK1 RC frames to one ESP32, surviving USB and CAN outages."""
import argparse
import glob
import json
import os
import select
import socket
import struct
import termios
import time
import traceback
import tty

RC_ID = 0x01E101B5
# Linux puts a filter containing CAN_ERR_FLAG (0x20000000) on RX_ERR.
# Match the extended data frame and all 29 ID bits, excluding that flag.
RC_MASK = socket.CAN_EFF_FLAG | getattr(socket, "CAN_RTR_FLAG", 0x40000000) | 0x1fffffff
CAN_FRAME = struct.Struct("=IB3x8s")
REMOTE_ON = CAN_FRAME.pack(socket.CAN_EFF_FLAG | 0x01E10115, 1, b"\x01")
# Linux LP64 (Orin). Python 3.8 does not expose SO_TIMESTAMPNS on every build.
TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
TIMESPEC = struct.Struct("@ll")
MAX_AGE_NS = 100_000_000
REPLY_LOG = "/tmp/rc_bridge_replies.log"
LOG_MAX = 8 * 1024 * 1024
USB_GLOB = "/dev/serial/by-id/usb-VCC-GND_YD-ESP32-S3_*-if00"


def decode(frame):
    if len(frame) != CAN_FRAME.size:
        return None
    can_id, length, data = CAN_FRAME.unpack(frame)
    if can_id != (socket.CAN_EFF_FLAG | RC_ID) or length != 7:
        return None
    switches, *axes = struct.unpack("B6b", data[:7])
    if any(abs(v) > 100 for v in axes):
        return None
    return dict(type="mark1_rc", swa=switches & 3, swb=(switches >> 2) & 3,
                swc=(switches >> 4) & 3, swd=(switches >> 6) & 3,
                lx=axes[0], ly=axes[1], rx=axes[2], ry=axes[3],
                knob_l=axes[4], knob_r=axes[5])


def open_bus(name):
    bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                       struct.pack("=II", socket.CAN_EFF_FLAG | RC_ID, RC_MASK))
        bus.setsockopt(socket.SOL_SOCKET, TIMESTAMPNS, 1)
        bus.bind((name,))
        bus.setblocking(False)
        return bus
    except Exception:
        bus.close()
        raise


def latest_frame(bus):
    """Drain queued samples. Never play out old stick or switch movements."""
    last = None
    while True:
        try:
            last = bus.recvmsg(CAN_FRAME.size, socket.CMSG_SPACE(TIMESPEC.size))
        except BlockingIOError:
            break
    if last is not None:
        frame, control, _, _ = last
        for level, kind, stamp in control:
            if (level, kind) == (socket.SOL_SOCKET, TIMESTAMPNS) and len(stamp) >= TIMESPEC.size:
                sec, ns = TIMESPEC.unpack_from(stamp)
                received = sec * 1_000_000_000 + ns
                if 0 <= time.time_ns() - received <= MAX_AGE_NS:
                    return decode(frame), received
    return None, 0


def request_feedback(bus, now, request_at, valid_rc):
    if valid_rc:
        return now + 1.0
    if now >= request_at:
        bus.send(REMOTE_ON)  # Request RC reporting only.
        return now + 2.0
    return request_at


class ReplyLog:
    def __init__(self):
        self.file = None

    def write(self, data):
        try:
            if self.file is None:
                self.file = open(REPLY_LOG, "ab", buffering=0)
            if self.file.tell() >= LOG_MAX:
                self.file.close()
                self.file = None
                os.replace(REPLY_LOG, REPLY_LOG + ".1")
                self.file = open(REPLY_LOG, "ab", buffering=0)
            self.file.write(data)
        except OSError:
            # Logging errors must not restart the chassis startup script.
            self.close()

    def close(self):
        if self.file is not None:
            self.file.close()
            self.file = None


class Board:
    """Require a fresh status handshake and allow at most one outstanding packet."""
    def __init__(self, path):
        self.path = path
        self.fd = None
        self.retry = 0.0
        self.seq = 0
        self.log = ReplyLog()

    def connect(self, now):
        self.retry = now + 1.0
        if not self.path:
            paths = glob.glob(USB_GLOB)
            if len(paths) != 1:
                return
            self.path = paths[0]
        self.fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd, termios.TCSANOW)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.buffer = bytearray()
        self.repl = False
        self.ready_since = None
        self.pending = None
        self.probe = now + 0.4
        print("Waiting for can_status on", self.path, flush=True)

    def disconnect(self, now):
        self.retry = now + 1.0
        if self.fd is not None:
            try:
                termios.tcflush(self.fd, termios.TCOFLUSH)
            except (OSError, termios.error):
                pass
            os.close(self.fd)
            self.fd = None
            print("USB lost, waiting for", self.path, flush=True)

    def receive(self, now):
        data = os.read(self.fd, 4096)
        if not data:
            raise OSError("serial EOF")
        self.log.write(data)
        self.buffer.extend(data)
        prompt = max(self.buffer.rfind(b">>> "), self.buffer.rfind(b"raw REPL"))
        boot = max(self.buffer.rfind(b"code.py output:"), self.buffer.rfind(b"soft reboot"))
        if prompt > boot:
            self.repl = True
            self.pending = self.ready_since = None
        elif boot > prompt:
            self.repl = False
            self.pending = self.ready_since = None
            self.probe = now + 0.4
        while b"\n" in self.buffer:
            line, _, self.buffer = self.buffer.partition(b"\n")
            if self.pending is None or self.repl or now >= self.deadline:
                continue
            try:
                reply = json.loads(line)
            except (ValueError, RecursionError):
                continue
            if isinstance(reply, dict) and (reply.get("type"), reply.get("seq")) == self.pending:
                if self.ready_since is None:
                    self.ready_since = time.time_ns()
                    print("ESP32 handshake OK", self.path, flush=True)
                self.pending = None
                self.probe = now + 2.0
        if len(self.buffer) > 4096:
            del self.buffer[:-64]

    def forward(self, now, values, received):
        if self.repl:
            return
        if self.pending is not None:
            if now >= self.deadline:
                raise OSError("USB acknowledgement timeout")
            return
        if (self.ready_since is not None and values is not None
                and received >= self.ready_since and 0 <= time.time_ns() - received <= MAX_AGE_NS):
            packet, sign, expected = values, 1, "mark1_rc_ack"
        elif now >= self.probe:
            packet, sign, expected = {"type": "can_status"}, -1, "can_status"
        else:
            return
        self.seq = max(self.seq + 1, time.monotonic_ns() // 1_000_000)
        packet["seq"] = sign * self.seq
        raw = (json.dumps(packet, separators=(",", ":")) + "\n").encode("ascii")
        if os.write(self.fd, raw) != len(raw):
            raise OSError("short USB write")
        self.pending = expected, packet["seq"]
        self.deadline = now + 0.5


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial")
    parser.add_argument("--can", default="can0")
    args = parser.parse_args()
    board = Board(args.serial)
    bus = None
    retry_bus = 0.0
    try:
        while True:
            now = time.monotonic()
            if bus is None and now >= retry_bus:
                try:
                    bus = open_bus(args.can)
                    request_at = now + 1.0
                except OSError:
                    retry_bus = now + 1.0
            if board.fd is None and now >= board.retry:
                try:
                    board.connect(now)
                except (OSError, termios.error):
                    board.disconnect(now)
            sources = [s for s in (bus, board.fd) if s is not None]
            readable, _, _ = select.select(sources, [], [], 0.05)
            now = time.monotonic()
            values, received = None, 0
            if bus is not None:
                try:
                    if bus in readable:
                        values, received = latest_frame(bus)
                    request_at = request_feedback(bus, now, request_at, values is not None)
                except OSError:
                    bus.close()
                    bus = None
                    retry_bus = now + 1.0
            if board.fd is not None:
                try:
                    if board.fd in readable:
                        board.receive(now)
                    board.forward(now, values, received)
                except (OSError, termios.error) as err:
                    print("Serial unavailable:", err, flush=True)
                    board.disconnect(now)
    finally:
        board.disconnect(time.monotonic())
        board.log.close()
        if bus is not None:
            bus.close()


if __name__ == "__main__":
    # Keep retrying inside this process. Restarting the service would also
    # re-run the chassis start-up sequence, which a bridge failure must not do.
    while True:
        try:
            main()
        except Exception:
            traceback.print_exc()
            time.sleep(2.0)
