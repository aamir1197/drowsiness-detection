import json

import pytest

from drowsiness_detector import DEFAULT_PREFIX, VisionNode
from ear import CONSEC_FRAMES


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def setup():
    clock = Clock()
    sent = []
    node = VisionNode(lambda topic, payload: sent.append((topic, json.loads(payload))),
                      clock=clock, verbose=False)
    return node, clock, sent


def vision(sent):
    return [p for t, p in sent if t == DEFAULT_PREFIX + "vision"]


def test_publishes_five_times_a_second(setup):
    node, clock, sent = setup
    node.on_frame(0.31)
    for _ in range(100):  # one second in 10 ms steps
        node.tick()
        clock.t += 0.01
    assert len(vision(sent)) == 5
    assert [p["seq"] for p in vision(sent)] == [1, 2, 3, 4, 5]
    assert vision(sent)[0] == {"seq": 1, "ear": 0.31, "drowsy": 0, "face": 1}


def test_publishes_at_once_when_the_decision_changes(setup):
    node, clock, sent = setup
    node.tick()
    before = len(vision(sent))
    for _ in range(CONSEC_FRAMES - 1):
        node.on_frame(0.10)
    assert len(vision(sent)) == before  # not drowsy yet, nothing extra sent
    node.on_frame(0.10)  # 48th closed frame
    msgs = vision(sent)
    assert len(msgs) == before + 1
    assert msgs[-1]["drowsy"] == 1
    node.on_frame(0.30)  # eyes open again
    assert vision(sent)[-1]["drowsy"] == 0


def test_no_face_is_sent_as_null_ear(setup):
    node, clock, sent = setup
    node.on_frame(None)
    node.tick()
    assert vision(sent)[-1] == {"seq": 1, "ear": None, "drowsy": 0, "face": 0}


def test_acks_give_round_trip_time(setup):
    node, clock, sent = setup
    node.tick()
    clock.t += 0.150
    node.on_message(DEFAULT_PREFIX + "ack", b'{"vseq": 1}')
    assert node.last_rtt_ms == pytest.approx(150)
    assert node.vision.acked_count == 1


def test_missing_ack_counts_as_lost(setup):
    node, clock, sent = setup
    node.tick()  # seq 1, never acked
    clock.t += 2.5
    node.tick()  # seq 2
    assert node.vision.lost == 1


def test_telemetry_alerts_and_status(setup):
    node, clock, sent = setup
    p = DEFAULT_PREFIX
    node.on_message(p + "sensor", json.dumps({"seq": 1, "alert": "NORMAL", "tilt": 2.0}).encode())
    node.on_message(p + "sensor", json.dumps({"seq": 3, "alert": "DROWSY", "tilt": 2.0}).encode())
    node.on_message(p + "alert", b'{"from":"NORMAL","alert":"DROWSY","cause":"vision"}')
    node.on_message(p + "status", b"offline")
    assert node.telemetry.missed == 1
    assert node.esp["alert"] == "DROWSY"
    assert node.alerts == 1
    assert node.device_status == "offline"
    assert "ESP32 DROWSY" in node.status_line()


def test_ignores_junk_and_other_topics(setup):
    node, clock, sent = setup
    node.on_message(DEFAULT_PREFIX + "sensor", b"not json")
    node.on_message(DEFAULT_PREFIX + "sensor", b"[1,2]")
    node.on_message("someone/else/sensor", b'{"seq": 9}')
    assert node.telemetry.received == 0


def test_messages_that_never_left_are_not_lost():
    clock = Clock()
    node = VisionNode(lambda t, p: False, clock=clock, verbose=False)  # e.g. not connected
    node.tick()
    clock.t += 3
    node.tick()
    assert node.vision.lost == 0 and not node.vision.pending
