"""Vision node + ESP32 stand-in talking through a real (local) MQTT broker."""
import csv
import threading

import pytest

pytest.importorskip("paho.mqtt")

import drowsiness_detector  # noqa: E402
from esp32_stub import Esp32Stub  # noqa: E402

PREFIX = "test/drowsiness/driver/"


def test_full_loop_over_mqtt(broker_port, tmp_path):
    stub = Esp32Stub("127.0.0.1", broker_port, PREFIX, tilt_script="0:60", loop_script=False)
    th = threading.Thread(target=stub.run, kwargs={"duration": 30}, daemon=True)
    th.start()
    try:
        rc = drowsiness_detector.main([
            "--broker", "127.0.0.1", "--port", str(broker_port), "--prefix", PREFIX,
            "--source", "synthetic", "--script", "open:2,closed:4.5,open:2",
            "--logs", str(tmp_path),
        ])
    finally:
        stub.stop()
        th.join(5)
    assert rc == 0

    summary = next(tmp_path.glob("summary_*.txt")).read_text()
    print(summary)
    assert "lost: 0" in summary
    assert "round trip (ms)" in summary
    assert "missed: 0" in summary

    rtts = list(csv.DictReader(next(tmp_path.glob("rtt_log_*.csv")).open()))
    assert len(rtts) >= 30  # ~5 Hz for ~8.5 s
    assert all(float(r["rtt_ms"]) < 500 for r in rtts)

    alerts = list(csv.DictReader(next(tmp_path.glob("alert_log_*.csv")).open()))
    assert [(a["from"], a["alert"], a["cause"]) for a in alerts] == [
        ("NORMAL", "DROWSY", "vision"),
        ("DROWSY", "NORMAL", "cleared"),
    ]
