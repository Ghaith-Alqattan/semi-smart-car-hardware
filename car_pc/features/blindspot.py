import threading
import time

class BlindSpotController(threading.Thread):
    def __init__(self, state):
        super().__init__(daemon=True)
        self.state = state
        self._stop = threading.Event()

    def stop(self):
        self._stop.set()

    @staticmethod
    def warn_level(d: float) -> int:
        # same thresholds as your buzzer sketch
        if d <= 0:
            return 0
        if 0 < d < 6.0:
            return 3
        if 5.0 < d < 11.0:
            return 2
        if 10.0 < d < 20.0:
            return 1
        return 0

    def run(self):
        while not self._stop.is_set():
            time.sleep(0.05)

            with self.state.lock:
                enabled = (
                    self.state.features.blindSpot and
                    (not self.state.features.emergencyStop) and
                    (not self.state.autopark.active)
                )
                left = self.state.telemetry.leftCm
                right = self.state.telemetry.rightCm

            if not enabled:
                with self.state.lock:
                    self.state.blind.active = False
                    self.state.blind.leftWarning = False
                    self.state.blind.rightWarning = False
                    self.state.blind.beepLevel = 0
                continue

            ll = self.warn_level(left)
            rr = self.warn_level(right)
            beep = max(ll, rr)

            with self.state.lock:
                self.state.blind.active = True
                self.state.blind.leftWarning = ll > 0
                self.state.blind.rightWarning = rr > 0
                self.state.blind.beepLevel = beep
