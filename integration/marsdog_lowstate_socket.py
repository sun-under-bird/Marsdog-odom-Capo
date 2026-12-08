"""Same-host transport for the existing 14-axis LowState layout."""
import ctypes
import math
import socket
import stat
import struct
import time
from pathlib import Path

from marsdog_lowstate import LowState


VELOCITY_PACKET = struct.Struct("!ddd")


class UnixDatagramReader:
    def __init__(self, path):
        self.path = Path(path)
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            self.socket.setblocking(False)
            self.socket.bind(str(self.path))
            entry = self.path.lstat()
            self.identity = (entry.st_dev, entry.st_ino)
            self.path.chmod(0o600)
        except BaseException:
            self.close()
            raise

    def receive(self, max_bytes):
        try:
            return self.socket.recv(max_bytes)
        except BlockingIOError:
            return None

    def close(self):
        self.socket.close()
        try:
            entry = self.path.lstat()
        except FileNotFoundError:
            return
        if stat.S_ISSOCK(entry.st_mode) and (entry.st_dev, entry.st_ino) == getattr(self, "identity", None):
            self.path.unlink()


class UnixLowStateReader(UnixDatagramReader):
    def __init__(self, path, max_delay=.2):
        super().__init__(path)
        self.max_delay = max_delay

    def take(self):
        size = ctypes.sizeof(LowState)
        packet = self.receive(size + 1)
        if packet is None:
            return None
        if len(packet) != size:
            raise ValueError("Invalid local LowState datagram size")
        state = LowState.from_buffer_copy(packet)
        age = time.monotonic() - state.snapshot_mono_s
        if not math.isfinite(age) or not -.001 <= age <= self.max_delay:
            raise ValueError("Local LowState snapshot is stale or invalid")
        return state


class UnixDatagramWriter:
    def __init__(self, path):
        self.path = str(path)
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setblocking(False)

    def send(self, packet):
        try:
            self.socket.sendto(packet, self.path)
        except OSError:
            return False
        return True

    def close(self):
        self.socket.close()


class UnixLowStateWriter(UnixDatagramWriter):
    def send(self, state):
        return super().send(bytes(state))
