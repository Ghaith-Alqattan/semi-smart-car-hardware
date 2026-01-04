from __future__ import annotations

import threading
import time
from transport.protocol import DriveCmd
from core.mixer import mix_normal
from config import CONTROL_HZ

class ControlLoop(threading.Thread):
    def __init__(self, state, link):
        super().__init__(daemon=True)
        self.state = state
        self.link = link
        self._stop = threading.Event()

    def stop(self):
        self._stop.set()

    def run(self):
        period = 1.0 / float(CONTROL_HZ)

        while not self._stop.is_set():
            t0 = time.monotonic()

            with self.state.lock:
                # emergency wins
                if self.state.features.emergencyStop:
                    out = DriveCmd(0, 0, 0, 0, 0, 0)
                    self.state.last_out = out
                    self.state.spin.until_ts = 0.0
                    self.link.send(out)
                    time.sleep(period)
                    continue

                # autopark exclusive
                if self.state.autopark.active:
                    out = self.state.override_cmd
                    out.mode = 2
                    out.buzzer = 0
                    self.state.last_out = out
                    self.link.send(out)
                    time.sleep(period)
                    continue

                # spin timing
                now = self.state.now()
                if self.state.spin.pending:
                    self.state.spin.pending = False
                if not (now < self.state.spin.until_ts):
                    self.state.spin.until_ts = 0.0

                out = mix_normal(
                    self.state.features,
                    self.state.manual,
                    self.state.cruise_speed_power,
                    self.state.blind.beepLevel if self.state.features.blindSpot else 0,
                    self.state.spin,
                )
                self.state.last_out = out

            self.link.send(out)

            dt = time.monotonic() - t0
            sleep_s = period - dt
            if sleep_s > 0:
                time.sleep(sleep_s)
