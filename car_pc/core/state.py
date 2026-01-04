from __future__ import annotations

import threading
import time
from dataclasses import dataclass

from transport.protocol import Telemetry, DriveCmd
from config import MAX_POWER


@dataclass
class FeatureFlags:
    adaptiveCruise: bool = False
    blindSpot: bool = False
    autoParking: bool = False
    emergencyStop: bool = False


@dataclass
class ManualInput:
    x: float = 0.0
    y: float = 0.0


@dataclass
class CruiseState:
    targetSpeedKmh: float = 0.0
    followingDistance: str = "medium"
    setpointCm: float = 0.0


@dataclass
class BlindSpotState:
    active: bool = False
    leftWarning: bool = False
    rightWarning: bool = False
    beepLevel: int = 0


@dataclass
class AutoParkState:
    active: bool = False
    stage: str = "idle"
    progress: float = 0.0
    side: str = "none"



@dataclass
class SpinState:
    direction: str = "right"
    until_ts: float = 0.0
    pending: bool = False


class SharedState:
    def __init__(self):
        self.lock = threading.RLock()

        self.features = FeatureFlags()
        self.manual = ManualInput()
        self.cruise = CruiseState()
        self.blind = BlindSpotState()
        self.autopark = AutoParkState()
        self.spin = SpinState()

        self.telemetry = Telemetry()
        self.cruise_speed_power: float = 0.0

        self.override_cmd: DriveCmd = DriveCmd(0, 0, 0, 0, 2, 0)
        self.last_out: DriveCmd = DriveCmd(0, 0, 0, MAX_POWER, 0, 0)

    def now(self) -> float:
        return time.monotonic()
