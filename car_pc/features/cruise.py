import threading
import time
from config import MAX_POWER, MAX_KMH, Kp, Ki, Kd, CRUISE_SAMPLE_S

class CruiseController(threading.Thread):
    def __init__(self, state):
        super().__init__(daemon=True)
        self.state = state
        self._stop = threading.Event()

        self._i = 0.0
        self._last_err = None
        self._last_t = None
        self._buf = [30.0, 30.0, 30.0]
        self._bi = 0

    def stop(self):
        self._stop.set()

    def run(self):
        while not self._stop.is_set():
            time.sleep(CRUISE_SAMPLE_S)

            with self.state.lock:
                enabled = (
                    self.state.features.adaptiveCruise and
                    (not self.state.features.emergencyStop) and
                    (not self.state.autopark.active)
                )
                dist = self.state.telemetry.frontCm
                follow = self.state.cruise.followingDistance
                target_kmh = float(self.state.cruise.targetSpeedKmh)

            if not enabled:
                with self.state.lock:
                    self.state.cruise_speed_power = 0.0
                self._i = 0.0
                self._last_err = None
                self._last_t = None
                continue

            # setpoint by follow distance
            if follow == "short":
                setpoint = 20.0
            elif follow == "long":
                setpoint = 40.0
            else:
                setpoint = 30.0

            if dist <= 0:
                dist = setpoint

            # 3-sample average filter
            self._buf[self._bi] = dist
            self._bi = (self._bi + 1) % 3
            dist_f = sum(self._buf) / 3.0

            now = time.monotonic()
            if self._last_t is None:
                self._last_t = now
            dt = max(0.001, now - self._last_t)
            self._last_t = now

            err = dist_f - setpoint
            self._i += err * dt
            self._i = max(-200.0, min(200.0, self._i))

            d = 0.0 if self._last_err is None else (err - self._last_err) / dt
            self._last_err = err

            out = (Kp * err) + (Ki * self._i) + (Kd * d)
            out = max(0.0, min(MAX_POWER, out))

            # stop if within 2cm
            if abs(dist_f - setpoint) < 2.0:
                out = 0.0

            # realistic speed cap (0..10 km/h mapped to 0..MAX_POWER)
            target_kmh = max(0.0, min(MAX_KMH, target_kmh))
            speed_cap = (target_kmh / MAX_KMH) * MAX_POWER
            out = min(out, speed_cap)

            with self.state.lock:
                self.state.cruise.setpointCm = setpoint
                self.state.cruise_speed_power = out
