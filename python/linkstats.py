"""Round-trip latency and message loss, measured from real MQTT traffic.

Vision link (PC -> broker -> ESP32 -> broker -> PC)
  Every vision message carries a sequence number n. The PC notes when it sends n,
  the ESP32 echoes n on .../ack, and the PC notes when the echo arrives:

      RTT = t_ack - t_sent        (both read from the PC's own clock)
      one-way latency ~= RTT / 2

  RTT     round-trip time, in milliseconds
  t_sent  PC clock time when vision message n was published
  t_ack   PC clock time when the ack for n arrived

  A vision message with no ack within LOSS_TIMEOUT_S counts as lost:

      loss % = lost / (acked + lost) * 100

Telemetry link (ESP32 -> broker -> PC)
  Each .../sensor message has its own sequence number, so a jump from 41 to 43
  means one message was missed.
"""
from __future__ import annotations

import statistics
from dataclasses import dataclass, field

LOSS_TIMEOUT_S = 2.0


def percentile(values: list[float], p: float) -> float:
    """p-th percentile (0-100) with linear interpolation between ranks."""
    if not values:
        raise ValueError("no values")
    xs = sorted(values)
    if len(xs) == 1:
        return xs[0]
    k = (len(xs) - 1) * p / 100.0
    lo = int(k)
    hi = min(lo + 1, len(xs) - 1)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


@dataclass
class VisionLink:
    timeout_s: float = LOSS_TIMEOUT_S
    pending: dict[int, float] = field(default_factory=dict)
    rtts_ms: list[float] = field(default_factory=list)
    lost: int = 0
    late_acks: int = 0

    def sent(self, seq: int, t: float) -> None:
        self.pending[seq] = t

    def acked(self, seq: int, t: float) -> float | None:
        """Record an ack. Returns the RTT in ms, or None for an unknown/late ack."""
        sent = self.pending.pop(seq, None)
        if sent is None:
            self.late_acks += 1
            return None
        rtt = (t - sent) * 1000.0
        self.rtts_ms.append(rtt)
        return rtt

    def expire(self, now: float) -> int:
        """Count messages older than the timeout as lost. Returns how many expired now."""
        old = [s for s, t in self.pending.items() if now - t > self.timeout_s]
        for s in old:
            del self.pending[s]
        self.lost += len(old)
        return len(old)

    @property
    def acked_count(self) -> int:
        return len(self.rtts_ms)

    @property
    def loss_pct(self) -> float:
        total = self.acked_count + self.lost
        return 100.0 * self.lost / total if total else 0.0

    def rtt_stats(self) -> dict[str, float] | None:
        if not self.rtts_ms:
            return None
        r = self.rtts_ms
        return {
            "mean": statistics.fmean(r),
            "median": statistics.median(r),
            "p95": percentile(r, 95),
            "min": min(r),
            "max": max(r),
        }


@dataclass
class TelemetryLink:
    received: int = 0
    missed: int = 0
    restarts: int = 0
    last_seq: int | None = None

    def got(self, seq: int) -> int:
        """Record a telemetry sequence number. Returns how many were missed just before it."""
        self.received += 1
        gap = 0
        if self.last_seq is not None:
            if seq > self.last_seq + 1:
                gap = seq - self.last_seq - 1
                self.missed += gap
            elif seq <= self.last_seq:
                self.restarts += 1  # the ESP32 rebooted and started counting again
        self.last_seq = seq
        return gap

    @property
    def loss_pct(self) -> float:
        total = self.received + self.missed
        return 100.0 * self.missed / total if total else 0.0


def summary_text(vision: VisionLink, telemetry: TelemetryLink, alerts: int, header: str = "") -> str:
    lines = []
    if header:
        lines += [header, ""]
    lines.append("Vision link (PC -> ESP32 -> PC)")
    lines.append(
        f"  acked: {vision.acked_count}  lost: {vision.lost}  "
        f"loss: {vision.loss_pct:.2f} %  late acks: {vision.late_acks}"
    )
    st = vision.rtt_stats()
    if st:
        lines.append(
            "  round trip (ms): "
            + "  ".join(f"{k} {st[k]:.1f}" for k in ("mean", "median", "p95", "min", "max"))
        )
        lines.append(f"  one-way latency ~ RTT / 2: {st['median'] / 2:.1f} ms (from the median)")
    else:
        lines.append("  round trip: no acks received")
    lines.append("")
    lines.append("Telemetry link (ESP32 -> PC)")
    lines.append(
        f"  received: {telemetry.received}  missed: {telemetry.missed}  "
        f"loss: {telemetry.loss_pct:.2f} %  ESP32 restarts seen: {telemetry.restarts}"
    )
    lines.append("")
    lines.append(f"Alert state changes: {alerts}")
    return "\n".join(lines) + "\n"
