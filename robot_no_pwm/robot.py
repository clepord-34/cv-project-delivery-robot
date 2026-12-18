"""Delivery robot brain (Raspberry Pi 4), no-PWM version.

Each motor is only on or off. The robot keeps rolling and steers by switching
one wheel off.

Sharp pictures: the robot never looks while it is moving.
  * Searching: it nudges (short turn), stands still, looks, nudges again ...
  * Aligning: it nudges, stops to check the picture, and waits a second before driving.
  * Marker lost while driving: it stops at once and looks again before searching.

  python robot.py B            deliver to marker B
  add --headless to run without a window

Keys: space = go/stop, a-e = pick target, q = quit

Values are printed in the terminal, twice a second and on every state change:
  time_s, target, state, camera (1 = ok), detect_ms (YOLO time), loop_ms,
  offset (-1 left .. 1 right), width (share of frame), left, right (1 = forward, -1 = back, 0 = off),
  pulse_ms (> 0: one timed nudge, run and ended by the Arduino)
"""
import argparse, threading, time
import cv2
import numpy as np

# ---- tune these on the real robot ----
PORT, BAUD = "/dev/ttyACM0", 115200
CONF, IMGSZ = 0.50, 192
STOP_WIDTH = 0.40                     # arrived when marker fills % of frame width
ARRIVE_FRAMES = 3
TURN_AT = 0.35                         # |offset| above this: start steering
STRAIGHT_AT = 0.35                     # |offset| below this: finish alignment
TURN_MS = 200                          # length of each timed turn pulse (Arduino times it)
SETTLE = 1.8                           # stand still after a pulse so the camera
                                       #   image is sharp and YOLO has run on it (>= camera lag + detect time)
CENTER_WAIT = 2.0                      # pause after alignment before driving forward
LOST_PAUSE = 2.0                       # marker lost while driving: stop and look this long first


class Brain:
    """Turns what is seen into (left, right, pulse_ms).

    left/right: 1 = forward, -1 = back, 0 = off.
    pulse_ms > 0 means "do this once for pulse_ms, then stop" (the Arduino times it).
    pulse_ms == 0 means a normal continuous command.
    """
    def __init__(self, target):
        self.reset(target)

    def reset(self, target):
        self.target, self.hits, self.side, self.state = target, 0, 1, "SEARCH"
        self.turning = False
        self.wait_until = None            # None: look first, then start nudging
        self.center_wait_until = None

    def step(self, seen, now=None):   # seen: {name: (offset -1..1, width 0..1)}
        now = time.time() if now is None else now
        if self.state == "ARRIVED":
            return 0, 0, 0
        one_wheel = lambda: (0, 1) if self.side > 0 else (1, 0)

        if self.target not in seen:
            if self.state not in ("SEARCH", "LOST"):
                # was tracking it and lost it: stop dead and look again
                self.hits, self.turning, self.state = 0, False, "LOST"
                self.wait_until = now + LOST_PAUSE
                return 0, 0, 0
            if self.wait_until is None:               # just started: look before moving
                self.wait_until = now + SETTLE
            if now < self.wait_until:                  # standing still, looking
                return 0, 0, 0
            # still nothing after a sharp look: one short nudge, then stand still again
            self.state = "SEARCH"
            self.wait_until = now + TURN_MS / 1000 + SETTLE
            return self.side, -self.side, TURN_MS

        offset, width = seen[self.target]
        self.side = 1 if offset >= 0 else -1
        if width >= STOP_WIDTH:
            self.wait_until = None
            self.center_wait_until = None
            self.hits += 1
            self.state = "ARRIVED" if self.hits >= ARRIVE_FRAMES else "CHECKING"
            return 0, 0, 0
        self.hits = 0
        if self.state in ("ALIGN", "STEER") and self.wait_until is not None:
            if now < self.wait_until:
                return 0, 0, 0
            self.wait_until = None
        self.turning = abs(offset) > (STRAIGHT_AT if self.turning else TURN_AT)
        if self.turning:
            self.state = "STEER"
            self.wait_until = now + TURN_MS / 1000 + SETTLE
            return (*one_wheel(), TURN_MS)
        if self.state in ("ALIGN", "STEER"):
            self.state = "CENTER_WAIT"
            self.center_wait_until = now + CENTER_WAIT
            return 0, 0, 0
        if self.state == "CENTER_WAIT" and now < self.center_wait_until:
            return 0, 0, 0
        self.state = "APPROACH"
        self.center_wait_until = None
        return 1, 1, 0


class Real:
    """Camera + YOLO + Arduino."""
    def __init__(self):
        import serial
        from ultralytics import YOLO
        self.model = YOLO("marker_yolo.pt")
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            raise RuntimeError("cannot open camera")
        self.ser = serial.Serial(PORT, BAUD, timeout=0.1)
        time.sleep(2)                 # the Uno resets when the port opens
        self.lock = threading.Lock()  # the serial port is written from two threads
        self.frame, self.cmd, self.stamp, self.alive = None, (0, 0), 0.0, True
        self.detect_ms = 0.0
        self.threads = [threading.Thread(target=f, daemon=True) for f in (self._grab, self._send)]
        for t in self.threads:
            t.start()

    def _grab(self):                  # keep only the newest frame, to avoid lag
        while self.alive:
            ok, f = self.cap.read()
            self.frame = f if ok else None
            if not ok:
                time.sleep(0.1)

    def _write(self, text):
        with self.lock:
            self.ser.write(text.encode())

    def _send(self):                  # repeat the command; stop if the main loop stalls
        while self.alive:
            left, right = self.cmd if time.time() - self.stamp < 1.5 else (0, 0)
            self._write(f"{left} {right}\n")
            time.sleep(0.02)          # pass new commands on quickly

    def see(self):
        frame = self.frame
        if frame is None:
            return None, {}
        frame = frame.copy()
        h, w = frame.shape[:2]
        seen = {}
        start = time.time()
        result = self.model.predict(frame, conf=CONF, imgsz=IMGSZ, verbose=False)[0]
        self.detect_ms = (time.time() - start) * 1000
        for b in result.boxes:
            name = self.model.names[int(b.cls[0])]
            x1, y1, x2, y2 = (int(v) for v in b.xyxy[0].tolist())
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 0), 2)
            cv2.putText(frame, name, (x1, max(y1 - 6, 20)), 0, 0.8, (0, 220, 0), 2)
            width = (x2 - x1) / w
            if name not in seen or width > seen[name][1]:
                seen[name] = (((x1 + x2) / 2 - w / 2) / (w / 2), width)
        return frame, seen

    def drive(self, left, right, pulse_ms=0):
        if pulse_ms:                  # sent once; the Arduino runs it and stops by itself.
            self.cmd, self.stamp = (0, 0), time.time()   # the repeated command stays "stop"
            self._write(f"P {left} {right} {pulse_ms}\n")
        else:
            self.cmd, self.stamp = (left, right), time.time()

    def close(self):
        self.alive = False
        for t in self.threads:
            t.join(timeout=1)
        self._write("0 0\n")
        self.ser.close()
        self.cap.release()


class Monitor:
    """Prints the important values in the terminal."""
    FIELDS = ["time_s", "target", "state", "camera", "detect_ms", "loop_ms",
              "offset", "width", "left", "right", "pulse_ms"]

    def __init__(self):
        self.start = self.last = time.time()
        self.printed, self.state = 0.0, None

    def record(self, target, state, camera, detect_ms, seen, cmd):
        now = time.time()
        loop_ms, self.last = (now - self.last) * 1000, now
        offset, width = (f"{v:.2f}" for v in seen[target]) if target in seen else ("", "")
        row = [f"{now - self.start:.2f}", target, state, int(camera), f"{detect_ms:.0f}",
               f"{loop_ms:.0f}", offset, width, *cmd]
        if state != self.state or now - self.printed >= 0.5:
            print("  ".join(f"{k}={'-' if v == '' else v}" for k, v in zip(self.FIELDS, row)), flush=True)
            self.printed, self.state = now, state

def main():
    p = argparse.ArgumentParser()
    p.add_argument("target", nargs="?", default="A", type=str.upper, choices=list("ABCDE"))
    p.add_argument("--headless", action="store_true")
    args = p.parse_args()

    brain = Brain(args.target)
    robot = Real()
    monitor = Monitor()
    running = args.headless       # with a window, the robot waits for space
    if not args.headless:
        cv2.namedWindow("Delivery robot", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Delivery robot", 960, 720)
    try:
        while True:
            frame, seen = robot.see()
            camera = frame is not None
            cmd = brain.step(seen) if camera and running else (0, 0, 0)
            robot.drive(*cmd)
            state = "NO CAMERA" if not camera else brain.state if running else "PAUSED"
            monitor.record(brain.target, state, camera, robot.detect_ms, seen, cmd)
            if not camera:            # no picture: show a black one
                frame = np.zeros((480, 640, 3), np.uint8)
                time.sleep(0.05)

            if args.headless:
                if brain.state == "ARRIVED":
                    print(f"Arrived at {brain.target}")
                    break
            else:
                text = f"target {brain.target}  {state}  {robot.detect_ms:.0f} ms  motors {cmd[0]} {cmd[1]}" + (f" nudge {cmd[2]} ms" if cmd[2] else "")
                cv2.putText(frame, text, (10, 25), 0, 0.6, (255, 255, 255), 2)
                cv2.imshow("Delivery robot", frame)
                key = chr(cv2.waitKey(1) & 0xFF)
                if key == "q":
                    break
                elif key == " ":
                    running = not running
                elif key in "abcde":
                    brain.reset(key.upper())
    finally:
        robot.drive(0, 0)
        robot.close()


if __name__ == "__main__":
    main()