from __future__ import annotations

import asyncio
import json
import websockets

from config import TELEMETRY_BROADCAST_HZ, SPIN90_MS, MAX_KMH
from features.autopark import AutoParkController


class WSServer:
    def __init__(self, state, autopark: AutoParkController, host: str, port: int):
        self.state = state
        self.autopark = autopark
        self.host = host
        self.port = port
        self.clients = set()

    async def run(self):
        async with websockets.serve(self._handler, self.host, self.port):
            print(f"[WS] Server on ws://{self.host}:{self.port}")
            await self._broadcast_loop()

    async def _handler(self, ws):
        self.clients.add(ws)
        try:
            async for msg in ws:
                await self._handle_msg(msg)
        finally:
            self.clients.discard(ws)

    async def _handle_msg(self, msg: str):
        try:
            data = json.loads(msg)
        except Exception:
            return

        t = data.get("type")

        if t == "setFeature":
            feature = data.get("feature")
            enabled = bool(data.get("enabled"))

            with self.state.lock:
                if feature == "adaptiveCruise":
                    self.state.features.adaptiveCruise = enabled
                elif feature == "blindSpot":
                    self.state.features.blindSpot = enabled
                elif feature == "autoParking":
                    self.state.features.autoParking = enabled
                elif feature == "emergencyStop":
                    self.state.features.emergencyStop = enabled
                    if enabled:
                        self.autopark.cancel()
                        self.state.spin.until_ts = 0.0

        elif t == "cruiseConfig":
            with self.state.lock:
                if "targetSpeed" in data:
                    self.state.cruise.targetSpeedKmh = float(data["targetSpeed"])
                if "followingDistance" in data:
                    self.state.cruise.followingDistance = str(data["followingDistance"])

        elif t == "manual":
            x = float(data.get("x", 0))
            y = float(data.get("y", 0))
            with self.state.lock:
                self.state.manual.x = max(-1.0, min(1.0, x))
                self.state.manual.y = max(-1.0, min(1.0, y))

        elif t == "spin":
            d = "left" if data.get("dir") == "left" else "right"
            with self.state.lock:
                if not self.state.features.emergencyStop and not self.state.autopark.active:
                    self.state.spin.direction = d
                    self.state.spin.until_ts = self.state.now() + (SPIN90_MS / 1000.0)
                    self.state.spin.pending = True

        elif t == "autopark":
            action = data.get("action")

            if action == "start":
                side = "left" if data.get("side") == "left" else "right"

                with self.state.lock:
                    if self.state.features.emergencyStop:
                        return
                    self.state.features.autoParking = True

                self.autopark.request_start(side)

            elif action == "cancel":
                self.autopark.cancel()

    async def _broadcast_loop(self):
        period = 1.0 / float(TELEMETRY_BROADCAST_HZ)

        while True:
            await asyncio.sleep(period)
            if not self.clients:
                continue

            with self.state.lock:
                s = self.state.telemetry
                f = self.state.features
                c = self.state.cruise
                ap = self.state.autopark
                bs = self.state.blind
                out = self.state.last_out

                pkt = {
                    "type": "telemetry",
                    "sensors": {
                        "frontCm": s.frontCm,
                        "rightCm": s.rightCm,
                        "leftCm": s.leftCm,
                        "yawDeg": s.yawDeg,
                    },
                    "features": {
                        "adaptiveCruise": f.adaptiveCruise,
                        "blindSpot": f.blindSpot,
                        "autoParking": f.autoParking,
                        "emergencyStop": f.emergencyStop,
                    },
                    "cruise": {
                        "setpointCm": c.setpointCm,
                        "maxSpeed": MAX_KMH,
                        "targetSpeedKmh": c.targetSpeedKmh,
                        "followingDistance": c.followingDistance,
                        "outSpeed": float(out.maxP),
                        "outTurn": float(out.wz),
                        "headingSetpointDeg": 0.0,
                    },
                    "autopark": {
                        "active": ap.active,
                        "stage": ap.stage,
                        "progress": ap.progress,
                        "side": ap.side,
                    },
                    "blindSpot": {
                        "active": bs.active,
                        "leftWarning": bs.leftWarning,
                        "rightWarning": bs.rightWarning,
                        "beepLevel": bs.beepLevel,
                    },
                    "final": {
                        "angleDeg": 0.0,
                        "speed": out.maxP,
                        "turn": out.wz,
                        "buzzerLevel": out.buzzer,
                    },
                }

            dead = set()
            for ws in list(self.clients):
                try:
                    await ws.send(json.dumps(pkt))
                except Exception:
                    dead.add(ws)

            self.clients.difference_update(dead)
