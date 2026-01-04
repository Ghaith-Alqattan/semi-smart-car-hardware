import math
from transport.protocol import DriveCmd
from config import MAX_POWER, SPIN_POWER

def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x

def mix_normal(features, manual, cruise_speed, blind_beep, spin) -> DriveCmd:
    out = DriveCmd()
    out.buzzer = int(clamp(blind_beep, 0, 3))

    # spin override
    if spin.until_ts > 0:
        out.vx = 0.0
        out.vy = 0.0
        out.wz = 1.0 if spin.direction == "right" else -1.0
        out.maxP = SPIN_POWER
        out.mode = 0
        return out

    # cruise sets speed, manual sets direction
    if features.adaptiveCruise and cruise_speed > 0:
        x, y = float(manual.x), float(manual.y)
        mag = math.hypot(x, y)
        if mag < 0.2:
            dx, dy = 0.0, 1.0
        else:
            dx, dy = x / mag, y / mag

        out.vx = clamp(dx, -1.0, 1.0)
        out.vy = clamp(dy, -1.0, 1.0)
        out.wz = 0.0
        out.maxP = clamp(cruise_speed, 0.0, MAX_POWER)
        out.mode = 1  # cruise trims on Mega
        return out

    # manual only
    out.vx = clamp(float(manual.x), -1.0, 1.0)
    out.vy = clamp(float(manual.y), -1.0, 1.0)
    out.wz = 0.0
    out.maxP = MAX_POWER
    out.mode = 0
    return out
