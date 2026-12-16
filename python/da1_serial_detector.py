"""DA1 webcam drowsiness detector: OpenCV + dlib landmarks -> EAR -> ESP32 alert over USB serial.

Usage:
  python da1_serial_detector.py --port COM5            # Windows
  python da1_serial_detector.py --port /dev/ttyUSB0    # Linux
  python da1_serial_detector.py --no-serial            # run without the ESP32

Serial protocol (115200 baud): one byte per state change.
  b"1"  drowsy -> ESP32 turns on buzzer and red LED, moves the servo
  b"0"  awake  -> ESP32 turns everything off
"""
from __future__ import annotations

import argparse
import sys

import cv2
import dlib

from ear import CONSEC_FRAMES, EAR_THRESHOLD, DrowsinessMonitor, mean_ear


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--predictor", default="shape_predictor_68_face_landmarks.dat",
                    help="path to dlib's 68-point landmark model")
    ap.add_argument("--camera", type=int, default=0, help="camera index")
    ap.add_argument("--port", help="serial port of the ESP32")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-serial", action="store_true", help="don't talk to the ESP32")
    ap.add_argument("--threshold", type=float, default=EAR_THRESHOLD)
    ap.add_argument("--frames", type=int, default=CONSEC_FRAMES)
    return ap.parse_args()


def open_serial(args: argparse.Namespace):
    if args.no_serial:
        return None
    if not args.port:
        sys.exit("give --port for the ESP32, or --no-serial to run without it")
    import serial  # pyserial
    return serial.Serial(args.port, args.baud, timeout=0)


def main() -> None:
    args = parse_args()
    detector = dlib.get_frontal_face_detector()
    predictor = dlib.shape_predictor(args.predictor)
    monitor = DrowsinessMonitor(args.threshold, args.frames)
    link = open_serial(args)
    cam = cv2.VideoCapture(args.camera)
    if not cam.isOpened():
        sys.exit(f"cannot open camera {args.camera}")

    alarm = False
    try:
        while True:
            ok, frame = cam.read()
            if not ok:
                break
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            faces = detector(gray, 0)

            ear = None
            if faces:
                shape = predictor(gray, faces[0])
                pts = [(shape.part(i).x, shape.part(i).y) for i in range(68)]
                ear = mean_ear(pts)
                for i in range(36, 48):
                    cv2.circle(frame, pts[i], 1, (0, 255, 0), -1)

            drowsy = monitor.update(ear)
            if drowsy != alarm:
                alarm = drowsy
                if link:
                    link.write(b"1" if alarm else b"0")

            label = "no face" if ear is None else f"EAR {ear:.2f}"
            cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            if alarm:
                cv2.putText(frame, "DROWSY!", (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
            cv2.imshow("Drowsiness detection", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        if link:
            link.write(b"0")
            link.close()
        cam.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
