"""Vision node for the Smart Driver Drowsiness Detection & Alert System (DA2).

Reads the webcam, computes the eye aspect ratio (EAR) with OpenCV + dlib, decides
whether the eyes have been closed for about 3 s, and publishes that over MQTT to the
ESP32 edge node. It also listens to the ESP32 to show its fused decision on screen,
measures round-trip latency and message loss, and logs everything to CSV.

Topics (all under --prefix):
  vision  PC -> ESP32   {"seq", "ear", "drowsy", "face"}  5 times a second, and at once on change
  ack     ESP32 -> PC   {"vseq"}                          one per vision message
  sensor  ESP32 -> PC   telemetry, every 500 ms
  alert   ESP32 -> PC   {"from", "alert", "cause"}         on every state change
  status  ESP32 -> PC   "online" / "offline" (retained, Last Will)

Examples:
  python drowsiness_detector.py                       # webcam + public HiveMQ broker
  python drowsiness_detector.py --broker localhost    # your own broker
  python drowsiness_detector.py --source synthetic    # no camera: scripted eyes open/closed
Press q in the video window (or Ctrl+C) to stop; a summary is written to logs/.
"""
from __future__ import annotations

import argparse
import csv
import json
import random
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, Iterator, Optional

from ear import CONSEC_FRAMES, EAR_THRESHOLD, DrowsinessMonitor, mean_ear
from linkstats import LOSS_TIMEOUT_S, TelemetryLink, VisionLink, summary_text

DEFAULT_BROKER = "broker.hivemq.com"
DEFAULT_PREFIX = "vitcps/aamir1197/drowsiness/driver/"
HERE = Path(__file__).resolve().parent


def stamp() -> str:
    return datetime.now().isoformat(timespec="milliseconds")


# --------------------------------------------------------------------------- logs
class Logs:
    """CSV files for one run: vision, round trips, telemetry and alerts."""

    def __init__(self, folder: Path, run_id: str):
        folder.mkdir(parents=True, exist_ok=True)
        self.folder, self.run_id = folder, run_id
        self._files = []
        self.vision = self._open("vision_log", ["time", "seq", "ear", "drowsy", "face"])
        self.rtt = self._open("rtt_log", ["time", "seq", "rtt_ms"])
        self.telemetry = self._open(
            "telemetry_log", ["time", "seq", "alert", "ear", "tilt", "gyro", "vision", "buzzer", "led", "servo"]
        )
        self.alerts = self._open("alert_log", ["time", "from", "alert", "cause"])
        self._lock = threading.Lock()

    def _open(self, name, header):
        f = open(self.folder / f"{name}_{self.run_id}.csv", "w", newline="")
        self._files.append(f)
        w = csv.writer(f)
        w.writerow(header)
        return w

    def write(self, writer, row) -> None:
        with self._lock:
            writer.writerow(row)

    def close(self) -> None:
        for f in self._files:
            f.close()


# --------------------------------------------------------------------------- core logic
class VisionNode:
    """Everything except the camera and the MQTT socket, so it can be tested directly.

    publish(topic, payload) sends one MQTT message and returns False if it could not
    (for example, not connected yet); such messages are not counted as lost.
    MQTT callbacks arrive on another thread, so shared state is guarded by a lock.
    """

    def __init__(
        self,
        publish: Callable[[str, str], Optional[bool]],
        prefix: str = DEFAULT_PREFIX,
        rate_hz: float = 5.0,
        monitor: Optional[DrowsinessMonitor] = None,
        clock: Callable[[], float] = time.monotonic,
        logs: Optional[Logs] = None,
        verbose: bool = True,
    ):
        self.publish = publish
        self.prefix = prefix
        self.period = 1.0 / rate_hz
        self.monitor = monitor or DrowsinessMonitor()
        self.clock = clock
        self.logs = logs
        self.verbose = verbose
        self.lock = threading.Lock()

        self.seq = 0
        self.ear: Optional[float] = None
        self.drowsy = False
        self.last_sent = float("-inf")

        self.vision = VisionLink()
        self.telemetry = TelemetryLink()
        self.alerts = 0
        self.esp: dict = {}  # latest telemetry from the ESP32
        self.device_status = "unknown"
        self.last_rtt_ms: Optional[float] = None

    def topic(self, leaf: str) -> str:
        return self.prefix + leaf

    # ---- outgoing ----
    def on_frame(self, ear: Optional[float]) -> bool:
        """Feed one frame's EAR (None = no face). Publishes on change. Returns the decision."""
        drowsy = self.monitor.update(ear)
        with self.lock:
            changed = drowsy != self.drowsy
            self.ear, self.drowsy = ear, drowsy
        if changed:
            self.send()
        return drowsy

    def tick(self) -> None:
        """Call often: sends the regular 5 Hz message and expires unanswered ones."""
        now = self.clock()
        with self.lock:
            due = now - self.last_sent >= self.period
            self.vision.expire(now)
        if due:
            self.send()

    def send(self) -> None:
        now = self.clock()
        with self.lock:
            self.seq += 1
            seq, ear, drowsy = self.seq, self.ear, self.drowsy
            self.vision.sent(seq, now)
            self.last_sent = now
        payload = {
            "seq": seq,
            "ear": None if ear is None else round(ear, 3),
            "drowsy": int(drowsy),
            "face": int(ear is not None),
        }
        ok = self.publish(self.topic("vision"), json.dumps(payload, separators=(",", ":")))
        if ok is False:
            with self.lock:
                self.vision.pending.pop(seq, None)  # never left the PC: not a network loss
            return
        if self.logs:
            self.logs.write(self.logs.vision, [stamp(), seq, payload["ear"], payload["drowsy"], payload["face"]])

    # ---- incoming ----
    def on_message(self, topic: str, payload: bytes) -> None:
        now = self.clock()
        if not topic.startswith(self.prefix):
            return
        leaf = topic[len(self.prefix):]
        text = payload.decode("utf-8", "replace")
        if leaf == "status":
            with self.lock:
                self.device_status = text
            self._say(f"ESP32 is {text}")
            return
        try:
            data = json.loads(text)
        except ValueError:
            return  # ignore malformed messages
        if not isinstance(data, dict):
            return
        if leaf == "ack" and "vseq" in data:
            seq = int(data["vseq"])
            with self.lock:
                rtt = self.vision.acked(seq, now)
                if rtt is not None:
                    self.last_rtt_ms = rtt
            if rtt is not None and self.logs:
                self.logs.write(self.logs.rtt, [stamp(), seq, round(rtt, 2)])
        elif leaf == "sensor" and "seq" in data:
            with self.lock:
                self.telemetry.got(int(data["seq"]))
                self.esp = data
            if self.logs:
                self.logs.write(
                    self.logs.telemetry,
                    [stamp()] + [data.get(k) for k in ("seq", "alert", "ear", "tilt", "gyro", "vision", "buzzer", "led", "servo")],
                )
        elif leaf == "alert":
            with self.lock:
                self.alerts += 1
            if self.logs:
                self.logs.write(self.logs.alerts, [stamp(), data.get("from"), data.get("alert"), data.get("cause")])
            self._say(f"ALERT {data.get('from')} -> {data.get('alert')} (cause: {data.get('cause')})")

    # ---- reporting ----
    def status_line(self) -> str:
        with self.lock:
            st = self.vision.rtt_stats()
            ear = "  -  " if self.ear is None else f"{self.ear:.3f}"
            rtt = f"{st['median']:.0f} ms" if st else "-"
            return (
                f"EAR {ear} | vision {'DROWSY' if self.drowsy else 'awake'} | "
                f"ESP32 {self.esp.get('alert', '?')} tilt {self.esp.get('tilt', '-')} | "
                f"RTT median {rtt} | vision loss {self.vision.loss_pct:.1f}% | "
                f"telemetry missed {self.telemetry.missed}"
            )

    def summary(self, header: str = "") -> str:
        with self.lock:
            self.vision.expire(self.clock())
            return summary_text(self.vision, self.telemetry, self.alerts, header)

    def _say(self, msg: str) -> None:
        if self.verbose:
            print(f"[{datetime.now():%H:%M:%S}] {msg}", flush=True)


# --------------------------------------------------------------------------- sources
def synthetic_source(script: str, fps: float = 16.0, seed: int = 1) -> Iterator[tuple[None, Optional[float]]]:
    """Scripted EAR values for testing without a camera.

    script: comma-separated segments like "open:5,closed:4,noface:2" (state:seconds).
    """
    rng = random.Random(seed)
    levels = {"open": 0.31, "closed": 0.12, "noface": None}
    frame = 1.0 / fps
    next_t = time.monotonic()
    for part in script.split(","):
        state, secs = part.strip().split(":")
        if state not in levels:
            raise ValueError(f"unknown state {state!r}; use open, closed or noface")
        for _ in range(int(float(secs) * fps)):
            base = levels[state]
            ear = None if base is None else max(0.02, base + rng.gauss(0, 0.012))
            next_t += frame
            time.sleep(max(0.0, next_t - time.monotonic()))
            yield None, ear


def camera_source(index: int, predictor_path: Path):
    """Webcam frames with their EAR (None when no face is found) and eye landmarks."""
    import cv2  # imported here so tests and --source synthetic don't need OpenCV or dlib
    import dlib

    if not predictor_path.exists():
        sys.exit(
            f"Landmark model not found: {predictor_path}\n"
            "Download http://dlib.net/files/shape_predictor_68_face_landmarks.dat.bz2, unzip it,\n"
            "and put it next to this script (or pass --predictor)."
        )
    detector = dlib.get_frontal_face_detector()
    predictor = dlib.shape_predictor(str(predictor_path))
    cam = cv2.VideoCapture(index)
    if not cam.isOpened():
        sys.exit(f"Cannot open camera {index}")
    try:
        while True:
            ok, frame = cam.read()
            if not ok:
                break
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            faces = detector(gray, 0)
            if not faces:
                yield frame, None, None
                continue
            shape = predictor(gray, faces[0])
            pts = [(shape.part(i).x, shape.part(i).y) for i in range(68)]
            yield frame, mean_ear(pts), pts[36:48]
    finally:
        cam.release()


def draw_overlay(frame, node: VisionNode, eyes) -> None:
    import cv2

    green, red, orange, white = (60, 200, 60), (40, 40, 230), (0, 150, 255), (255, 255, 255)
    colors = {"NORMAL": green, "DROWSY": orange, "TILT_WARN": (0, 220, 255), "CRITICAL": red}
    if eyes:
        for p in eyes:
            cv2.circle(frame, p, 1, green, -1)
    with node.lock:
        ear, drowsy, esp, status, rtt = node.ear, node.drowsy, dict(node.esp), node.device_status, node.last_rtt_ms
    lines = [
        (f"EAR {ear:.3f}" if ear is not None else "No face", white),
        (f"Eyes: {'CLOSED' if drowsy else 'open'}", red if drowsy else green),
        (f"ESP32: {esp.get('alert', 'waiting...')}  tilt {esp.get('tilt', '-')} deg", colors.get(esp.get("alert"), white)),
        (f"Device {status}  |  RTT {rtt:.0f} ms" if rtt is not None else f"Device {status}", white),
    ]
    for i, (text, color) in enumerate(lines):
        y = 30 + 30 * i
        cv2.putText(frame, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(frame, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)


# --------------------------------------------------------------------------- main
def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--broker", default=DEFAULT_BROKER)
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--prefix", default=DEFAULT_PREFIX, help="topic prefix; must match the ESP32 and Node-RED")
    ap.add_argument("--source", choices=["camera", "synthetic"], default="camera")
    ap.add_argument("--camera", type=int, default=0, help="camera index")
    ap.add_argument("--predictor", type=Path, default=HERE / "shape_predictor_68_face_landmarks.dat")
    ap.add_argument("--script", default="open:5,closed:5,open:4,noface:3,open:4",
                    help="synthetic source: state:seconds segments (open, closed, noface)")
    ap.add_argument("--rate", type=float, default=5.0, help="vision messages per second")
    ap.add_argument("--threshold", type=float, default=EAR_THRESHOLD)
    ap.add_argument("--frames", type=int, default=CONSEC_FRAMES, help="consecutive low-EAR frames before DROWSY")
    ap.add_argument("--logs", type=Path, default=HERE / "logs")
    ap.add_argument("--no-window", action="store_true", help="don't open the video window")
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    import paho.mqtt.client as mqtt

    run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
    logs = Logs(args.logs, run_id)
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"vision-{random.randrange(16**6):06x}")
    node = VisionNode(
        publish=lambda t, p: client.publish(t, p, qos=0).rc == mqtt.MQTT_ERR_SUCCESS,
        prefix=args.prefix,
        rate_hz=args.rate,
        monitor=DrowsinessMonitor(args.threshold, args.frames),
        logs=logs,
    )

    def on_connect(c, userdata, flags, reason, props):
        if reason.is_failure:
            node._say(f"MQTT connect failed: {reason}")
            return
        node._say(f"connected to {args.broker}:{args.port}")
        for leaf in ("ack", "sensor", "alert", "status"):
            c.subscribe(node.topic(leaf), qos=0)

    client.on_connect = on_connect
    client.on_message = lambda c, u, msg: node.on_message(msg.topic, msg.payload)
    client.connect_async(args.broker, args.port, keepalive=15)
    client.loop_start()

    stop = threading.Event()

    def heartbeat():  # regular 5 Hz vision messages, independent of the camera frame rate
        while not stop.is_set():
            node.tick()
            time.sleep(0.01)

    threading.Thread(target=heartbeat, daemon=True).start()

    started = datetime.now()
    show = args.source == "camera" and not args.no_window
    last_print = 0.0
    try:
        if args.source == "camera":
            import cv2

            for frame, ear, eyes in camera_source(args.camera, args.predictor):
                node.on_frame(ear)
                if show:
                    draw_overlay(frame, node, eyes)
                    cv2.imshow("Drowsiness detection (q to quit)", frame)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
                if time.monotonic() - last_print > 2:
                    last_print = time.monotonic()
                    print(node.status_line(), flush=True)
            if show:
                cv2.destroyAllWindows()
        else:
            for _, ear in synthetic_source(args.script):
                node.on_frame(ear)
                if time.monotonic() - last_print > 2:
                    last_print = time.monotonic()
                    print(node.status_line(), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        time.sleep(LOSS_TIMEOUT_S + 0.2)  # let the last acks arrive before counting losses
        header = (
            "Drowsiness detector - communication summary\n"
            f"Broker: {args.broker}:{args.port}   prefix: {args.prefix}\n"
            f"Run: {started:%Y-%m-%d %H:%M:%S} to {datetime.now():%H:%M:%S}   source: {args.source}"
        )
        text = node.summary(header)
        path = args.logs / f"summary_{run_id}.txt"
        path.write_text(text)
        print("\n" + text + f"Saved to {path}")
        client.loop_stop()
        client.disconnect()
        logs.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
