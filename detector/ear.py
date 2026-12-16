"""Eye Aspect Ratio (EAR) and the drowsiness rule used by the detector.

EAR = (|p2 - p6| + |p3 - p5|) / (2 * |p1 - p4|)

  EAR        eye aspect ratio (no unit); large when the eye is open, near 0 when closed
  p1 ... p6  the six dlib landmarks around one eye, as (x, y) pixel coordinates:
             p1 and p4 are the eye corners, p2 and p3 sit on the upper lid,
             p6 and p5 sit on the lower lid directly below p2 and p3
  |a - b|    Euclidean distance between two landmarks

The driver is flagged as drowsy when the EAR stays below EAR_THRESHOLD for
CONSEC_FRAMES frames in a row (48 frames is about 3 s at 16 frames per second).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import dist
from typing import Sequence, Tuple

Point = Tuple[float, float]

EAR_THRESHOLD = 0.25
CONSEC_FRAMES = 48

# dlib 68-point model, 0-indexed: right eye 36-41, left eye 42-47
RIGHT_EYE = range(36, 42)
LEFT_EYE = range(42, 48)


def eye_aspect_ratio(eye: Sequence[Point]) -> float:
    """Return the EAR of one eye given its six landmarks p1..p6 in order."""
    if len(eye) != 6:
        raise ValueError("an eye needs exactly 6 landmarks")
    p1, p2, p3, p4, p5, p6 = eye
    width = dist(p1, p4)
    if width == 0:
        raise ValueError("eye corners coincide")
    return (dist(p2, p6) + dist(p3, p5)) / (2.0 * width)


def mean_ear(landmarks: Sequence[Point]) -> float:
    """Average EAR of both eyes from the 68 face landmarks."""
    right = [landmarks[i] for i in RIGHT_EYE]
    left = [landmarks[i] for i in LEFT_EYE]
    return (eye_aspect_ratio(right) + eye_aspect_ratio(left)) / 2.0


@dataclass
class DrowsinessMonitor:
    """Counts consecutive low-EAR frames and reports when the alarm should be on."""

    threshold: float = EAR_THRESHOLD
    consec_frames: int = CONSEC_FRAMES
    counter: int = field(default=0, init=False)

    def update(self, ear: float | None) -> bool:
        """Feed one frame's EAR (None when no face is found). Returns True while drowsy."""
        if ear is not None and ear < self.threshold:
            self.counter += 1
        else:
            self.counter = 0
        return self.counter >= self.consec_frames
