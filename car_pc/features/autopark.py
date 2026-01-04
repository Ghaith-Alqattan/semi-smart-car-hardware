import threading
from transport.protocol import encode_autopark_start, encode_autopark_cancel

class AutoParkController(threading.Thread):
    """
    Python-side autopark controller:
    - sends START/CANCEL to Mega
    - Mega runs autopark locally
    """
    def __init__(self, state, link):
        super().__init__(daemon=True)
        self.state = state
        self.link = link
        self._stop = threading.Event()

    def stop(self):
        self._stop.set()

    def request_start(self, side: str):
        with self.state.lock:
            self.state.features.autoParking = True
            self.state.features.adaptiveCruise = False
            self.state.features.blindSpot = False
            self.state.autopark.side = "left" if side == "left" else "right"
            self.state.autopark.stage = "starting"
            self.state.autopark.progress = 0.0
            self.state.autopark.active = True

        self.link.send_bytes(encode_autopark_start(side))

    def cancel(self):
        self.link.send_bytes(encode_autopark_cancel())
        with self.state.lock:
            self.state.autopark.stage = "cancel"
            self.state.autopark.active = False
            self.state.autopark.progress = 0.0

    def run(self):
        while not self._stop.is_set():
            self._stop.wait(0.5)
