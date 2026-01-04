import argparse
import asyncio

from core.state import SharedState
from transport.tcp_link import TCPLink
from core.control_loop import ControlLoop
from features.cruise import CruiseController
from features.blindspot import BlindSpotController
from features.autopark import AutoParkController
from net.ws_server import WSServer


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--esp_ip", required=True, help="ESP32 IP (e.g. 10.15.55.215)")
    ap.add_argument("--esp_port", type=int, default=3333)
    ap.add_argument("--ws_host", default="0.0.0.0")
    ap.add_argument("--ws_port", type=int, default=8765)
    args = ap.parse_args()

    state = SharedState()

    # ✅ called whenever telemetry arrives (T,...)
    def on_telem(telem):
        with state.lock:
            state.telemetry = telem

    # ✅ called whenever autopark status arrives (AP,...)
    def on_ap_status(ap_status):
        stage_map = {
            0: "idle",
            1: "scanning",
            2: "returning",
            3: "positioning",
            4: "depthCheck",
            5: "strafe",
            6: "done",
            7: "abort",
        }

        with state.lock:
            state.autopark.active = bool(ap_status.active)
            state.autopark.stage = stage_map.get(ap_status.stage, str(ap_status.stage))
            state.autopark.progress = float(ap_status.progress)
            state.autopark.side = str(ap_status.side)

            # if Mega says autopark is done/abort, clear feature flag
            if not ap_status.active:
                state.features.autoParking = False

    # ✅ TCP link now supports BOTH telemetry + autopark status
    link = TCPLink(args.esp_ip, args.esp_port, on_telem, on_ap=on_ap_status)
    link.start()

    cruise = CruiseController(state)
    blind = BlindSpotController(state)

    # ✅ autopark controller now only sends START/CANCEL to mega
    autopark = AutoParkController(state, link)

    control = ControlLoop(state, link)

    cruise.start()
    blind.start()
    autopark.start()
    control.start()

    ws = WSServer(state, autopark, args.ws_host, args.ws_port)

    try:
        asyncio.run(ws.run())
    except KeyboardInterrupt:
        pass
    finally:
        cruise.stop()
        blind.stop()
        autopark.stop()
        control.stop()
        link.stop()


if __name__ == "__main__":
    main()
