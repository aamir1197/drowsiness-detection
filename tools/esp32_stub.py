"""A stand-in for the ESP32 edge node, for trying the PC side without Wokwi or hardware.

It speaks the same MQTT protocol as esp32/sketch/sketch.ino: it acks every vision
message, fuses the vision decision with a scripted head tilt using the same rules
(tilt over 15 deg for 1 s, vision link lost after 2 s), and publishes sensor, alert
and status messages, with a Last Will. The real logic lives in esp32/sketch/fusion.h;
this file is only a test double.

  python tools/esp32_stub.py --broker localhost --tilt "0:10,27:6,31:10,0:10"
"""
from __future__ import annotations

import argparse
import json
import math
import random
import threading
import time

import paho.mqtt.client as mqtt

DEFAULT_PREFIX = "vitcps/aamir1197/drowsiness/driver/"
TILT_LIMIT, TILT_HOLD, VISION_TIMEOUT = 15.0, 1.0, 2.0


class Esp32Stub:
    def __init__(self, broker: str, port: int, prefix: str, tilt_script: str = "0:3600", loop_script: bool = True):
        self.prefix = prefix
        self.segments = [(float(a), float(b)) for a, b in (p.split(":") for p in tilt_script.split(","))]
        self.loop_script = loop_script
        self.lock = threading.Lock()
        self.vision_t = None
        self.drowsy = False
        self.face = False
        self.ear = None
        self.over_since = None
        self.state = "NORMAL"
        self.seq = 0
        self.stop_evt = threading.Event()
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"esp32-stub-{random.randrange(16**6):06x}")
        self.client.will_set(self.t("status"), "offline", qos=1, retain=True)
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect_async(broker, port, keepalive=15)

    def t(self, leaf: str) -> str:
        return self.prefix + leaf

    def _on_connect(self, c, u, flags, reason, props):
        if reason.is_failure:
            return
        c.publish(self.t("status"), "online", qos=1, retain=True)
        c.subscribe(self.t("vision"))

    def _on_message(self, c, u, msg):
        try:
            d = json.loads(msg.payload)
        except ValueError:
            return
        with self.lock:
            self.vision_t = time.monotonic()
            self.drowsy = bool(d.get("drowsy"))
            self.face = bool(d.get("face"))
            self.ear = d.get("ear")
        c.publish(self.t("ack"), json.dumps({"vseq": d.get("seq")}))

    def tilt_at(self, t: float) -> float:
        total = sum(s for _, s in self.segments)
        if self.loop_script:
            t %= total
        for deg, secs in self.segments:
            if t < secs:
                return deg
            t -= secs
        return self.segments[-1][0]

    def run(self, duration: float | None = None) -> None:
        self.client.loop_start()
        start = time.monotonic()
        next_sensor = start
        while not self.stop_evt.is_set():
            now = time.monotonic()
            if duration is not None and now - start > duration:
                break
            tilt = self.tilt_at(now - start) + random.gauss(0, 0.4)
            with self.lock:
                if tilt > TILT_LIMIT:
                    self.over_since = self.over_since or now
                else:
                    self.over_since = None
                vision_ok = self.vision_t is not None and now - self.vision_t <= VISION_TIMEOUT
                eyes = vision_ok and self.drowsy
                head = self.over_since is not None and now - self.over_since >= TILT_HOLD
                state = "CRITICAL" if eyes and head else "DROWSY" if eyes else "TILT_WARN" if head else "NORMAL"
                cause = "vision+tilt" if eyes and head else "vision" if eyes else "tilt" if head else "cleared"
                if state != self.state:
                    self.client.publish(self.t("alert"), json.dumps({"from": self.state, "alert": state, "cause": cause}))
                    self.state = state
                if now >= next_sensor:
                    next_sensor += 0.5
                    self.seq += 1
                    ax = math.tan(math.radians(max(tilt, 0)))
                    self.client.publish(self.t("sensor"), json.dumps({
                        "seq": self.seq,
                        "ear": self.ear if (vision_ok and self.face) else None,
                        "drowsy": int(self.drowsy), "face": int(self.face),
                        "vision": "OK" if vision_ok else "LOST",
                        "tilt": round(max(tilt, 0), 1), "gyro": round(abs(random.gauss(0, 3)), 1),
                        "ax": round(ax, 2), "ay": 0.0, "az": 1.0, "imu": 1,
                        "alert": state, "buzzer": int(state != "NORMAL"), "led": int(state != "NORMAL"),
                        "servo": int(state == "CRITICAL"), "uptime": int(now - start),
                    }))
            time.sleep(0.05)
        self.client.loop_stop()
        self.client.disconnect()

    def stop(self) -> None:
        self.stop_evt.set()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--broker", default="broker.hivemq.com")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--prefix", default=DEFAULT_PREFIX)
    ap.add_argument("--tilt", default="0:10,27:6,0:6,31:10,0:10", help="degrees:seconds segments, repeated")
    args = ap.parse_args()
    stub = Esp32Stub(args.broker, args.port, args.prefix, args.tilt)
    print(f"ESP32 stub on {args.broker}:{args.port}, Ctrl+C to stop")
    try:
        stub.run()
    except KeyboardInterrupt:
        stub.stop()


if __name__ == "__main__":
    main()
