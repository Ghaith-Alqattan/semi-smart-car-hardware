import socket
import threading
import time
from typing import Callable, Optional

from config import SWAP_SIDES
from transport.protocol import (
    DriveCmd, Telemetry, AutoParkStatus,
    parse_telem, parse_ap_status, encode_drive
)


class TCPLink:
    """
    Laptop <-> ESP32 TCP (IP:3333)
    Reads telemetry and autopark status and sends commands.
    Auto-reconnect.
    """

    def __init__(
        self,
        host: str,
        port: int,
        on_telem: Callable[[Telemetry], None],
        on_ap: Optional[Callable[[AutoParkStatus], None]] = None,
    ):
        self.host = host
        self.port = port
        self.on_telem = on_telem
        self.on_ap = on_ap

        self._sock: Optional[socket.socket] = None
        self._stop = threading.Event()
        self._tx_lock = threading.Lock()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)

    def start(self):
        self._rx_thread.start()

    def stop(self):
        self._stop.set()
        try:
            if self._sock:
                self._sock.close()
        except Exception:
            pass

    def send(self, cmd: DriveCmd):
        data = encode_drive(cmd)
        with self._tx_lock:
            s = self._sock
            if not s:
                return
            try:
                s.sendall(data)
            except Exception:
                try:
                    s.close()
                except Exception:
                    pass
                self._sock = None

    def send_bytes(self, data: bytes):
        with self._tx_lock:
            s = self._sock
            if not s:
                return
            try:
                s.sendall(data)
            except Exception:
                try:
                    s.close()
                except Exception:
                    pass
                self._sock = None

    def _connect(self) -> Optional[socket.socket]:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(5.0)
            s.connect((self.host, self.port))
            s.settimeout(None)
            print(f"[TCP] Connected to ESP32 {self.host}:{self.port}")
            return s
        except Exception as e:
            print(f"[TCP] Connect failed: {e}")
            return None

    def _rx_loop(self):
        buf = b""
        while not self._stop.is_set():
            if not self._sock:
                s = self._connect()
                if not s:
                    time.sleep(0.5)
                    continue
                self._sock = s

            try:
                chunk = self._sock.recv(1024)
                if not chunk:
                    raise ConnectionError("disconnected")
                buf += chunk

                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    line = line.strip()
                    if not line:
                        continue

                    text = line.decode(errors="ignore")

                    ap = parse_ap_status(text)
                    if ap:
                        if self.on_ap:
                            self.on_ap(ap)
                        continue

                    telem = parse_telem(text)
                    if telem:
                        if SWAP_SIDES:
                            telem.leftCm, telem.rightCm = telem.rightCm, telem.leftCm
                        self.on_telem(telem)
                        continue

            except Exception as e:
                print(f"[TCP] Disconnected: {e}")
                try:
                    self._sock.close()
                except Exception:
                    pass
                self._sock = None
                time.sleep(0.3)
