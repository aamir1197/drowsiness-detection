import pytest

from linkstats import TelemetryLink, VisionLink, percentile, summary_text


def test_percentile():
    assert percentile([5], 95) == 5
    assert percentile([1, 2, 3, 4], 50) == pytest.approx(2.5)
    assert percentile(list(range(1, 101)), 95) == pytest.approx(95.05)
    with pytest.raises(ValueError):
        percentile([], 50)


def test_round_trip_and_stats():
    v = VisionLink()
    for seq, (sent, ack) in enumerate([(0.0, 0.120), (0.2, 0.350), (0.4, 0.580)], start=1):
        v.sent(seq, sent)
        assert v.acked(seq, ack) == pytest.approx((ack - sent) * 1000)
    st = v.rtt_stats()
    assert st["min"] == pytest.approx(120)
    assert st["max"] == pytest.approx(180)
    assert st["median"] == pytest.approx(150)
    assert v.loss_pct == 0


def test_unanswered_messages_count_as_lost_only_after_2_s():
    v = VisionLink()
    v.sent(1, 0.0)
    v.sent(2, 1.0)
    assert v.expire(1.9) == 0
    assert v.expire(2.01) == 1  # seq 1 is now > 2 s old
    assert v.acked(2, 2.5) == pytest.approx(1500)
    assert v.lost == 1 and v.acked_count == 1
    assert v.loss_pct == pytest.approx(50)
    assert v.acked(1, 3.0) is None  # too late: already counted as lost
    assert v.late_acks == 1


def test_telemetry_gaps_and_restarts():
    t = TelemetryLink()
    assert t.got(41) == 0
    assert t.got(43) == 1  # 42 was missed
    assert t.got(44) == 0
    assert t.got(1) == 0  # ESP32 rebooted
    assert (t.received, t.missed, t.restarts) == (4, 1, 1)
    assert t.loss_pct == pytest.approx(20)


def test_summary_mentions_the_numbers():
    v = VisionLink()
    v.sent(1, 0.0)
    v.acked(1, 0.2)
    t = TelemetryLink()
    t.got(1)
    text = summary_text(v, t, alerts=3, header="Run X")
    assert text.startswith("Run X")
    assert "acked: 1  lost: 0" in text
    assert "median 200.0" in text
    assert "one-way latency ~ RTT / 2: 100.0 ms" in text
    assert "received: 1  missed: 0" in text
    assert "Alert state changes: 3" in text
    assert "no acks" in summary_text(VisionLink(), TelemetryLink(), 0)
