from __future__ import annotations
from dataclasses import dataclass


@dataclass
class Telemetry:
    t_ms: int = 0
    frontCm: float = -1.0
    rightCm: float = -1.0
    leftCm: float = -1.0
    yawDeg: float = 0.0


@dataclass
class DriveCmd:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    maxP: float = 0.0
    mode: int = 0
    buzzer: int = 0


@dataclass
class AutoParkStatus:
    active: bool = False
    stage: int = 0
    progress: float = 0.0
    side: str = "none"


def encode_drive(cmd: DriveCmd) -> bytes:
    return f"D,{cmd.vx:.3f},{cmd.vy:.3f},{cmd.wz:.3f},{cmd.maxP:.3f},{cmd.mode},{cmd.buzzer}\n".encode()


def encode_autopark_start(side: str) -> bytes:
    s = "L" if side == "left" else "R"
    return f"A,START,{s}\n".encode()


def encode_autopark_cancel() -> bytes:
    return "A,CANCEL\n".encode()


def parse_telem(line: str) -> Telemetry | None:
    if not line.startswith("T,"):
        return None
    p = line.strip().split(",")
    if len(p) < 6:
        return None
    try:
        return Telemetry(
            t_ms=int(float(p[1])),
            frontCm=float(p[2]),
            rightCm=float(p[3]),
            leftCm=float(p[4]),
            yawDeg=float(p[5]),
        )
    except ValueError:
        return None


def parse_ap_status(line: str) -> AutoParkStatus | None:
    # AP,active,stage,progress,side
    if not line.startswith("AP,"):
        return None
    p = line.strip().split(",")
    if len(p) < 5:
        return None
    try:
        return AutoParkStatus(
            active=bool(int(p[1])),
            stage=int(p[2]),
            progress=float(p[3]),
            side=str(p[4]),
        )
    except Exception:
        return None
