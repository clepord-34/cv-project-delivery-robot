"""Delivery robot brain (Raspberry Pi 4).

  python robot.py B            deliver to marker B
  add --headless to run without a window

Keys: space = go/stop, a-e = pick target, q = quit

When the robot arrives, the LED on the Arduino (pin 13) lights up and stays on.

Values are printed in the terminal, twice a second and on every state change:
  time_s, target, state, camera (1 = ok), detect_ms (YOLO time), loop_ms,
  offset (-1 left .. 1 right), width (share of frame), left, right (motor command)
"""
import argparse, threading, time
import cv2
import numpy as np

# ---- tune these on the real robot ----
PORT, BAUD = "/dev/ttyACM0", 115200
MODEL = "marker_yolo_ncnn_model"      # NCNN folder, or "marker_yolo.pt" to use the PyTorch model
CONF, IMGSZ = 0.50, 384             # NCNN ignores IMGSZ and uses its export size (384, in metadata.yaml); IMGSZ only applies to a .pt MODEL
DRIVE, SEARCH = 140, 130    # PWM, 0-255
STOP_WIDTH = 0.40                     # arrived when marker fills % of frame width
ARRIVE_FRAMES = 3
CENTER_OK = 0.10                      # |offset| at or below this = truly centred: aligning stops, robot drives straight
REALIGN_AT = 0.25                     # while driving straight, |offset| above this: stop and align again (gap = no chatter)
ALIGN = 130                            # PWM for that turn; raise it if the wheels stall
ALIGN_ON, ALIGN_OFF = 0.20, 1.80      # turn pulse, then stop and check alignment
TOWARD = -1                           # motor sign that turns the robot TOWARDS the marker (left = TOWARD*side*speed).
                                      # ALIGN was verified on the robot with this sign; search and steering now share it.
                                      # If everything turns the wrong way after a wiring change, flip just this one.
EDGE_LIMIT = 0.92                     # also align if the marker's outer edge gets this close to the frame edge (about to be lost)
CENTER_WAIT = 2.0                     # pause after alignment before driving forward
SEARCH_ON, SEARCH_OFF = 0.20, 1.80    # searching pulses: turn this long (s), then stand still and look
LOST_PAUSE = 3.0                      # target lost while closing in: stand still this long (s) before searching
LED_HOLD_S = 5                        # --headless only: keep the program (and the LED) alive this long (s) after arriving.
                                      # The Uno resets when the serial port closes, which turns the LED off.


class Brain:
    """Turns what is seen into (left, right, hold): motor speeds, and for how many
    seconds they should last (None = until the next command)."""
    TRACKING = ("ALIGN", "CENTER_WAIT", "APPROACH", "CHECKING")

    def __init__(self, target):
        self.reset(target)

    def reset(self, target):
        self.target, self.hits, self.side, self.state = target, 0, 1, "SEARCH"
        # LOST: when the target was lost. SEARCH: when the current turn / look phase began.
        self.turning, self.since = True, time.monotonic()
        self.align_turning, self.align_since = True, None
        self.center_since = None

    def search(self, now):            # pulse: turn a little, stand still and look, repeat
        if now - self.since >= (SEARCH_ON if self.turning else SEARCH_OFF):
            self.turning, self.since = not self.turning, now
        if not self.turning:
            return 0, 0, None
        hold = max(SEARCH_ON - (now - self.since), 0.05)   # the turn ends on time even if the loop is slow
        return TOWARD * SEARCH * self.side, -TOWARD * SEARCH * self.side, hold

    def step(self, seen):             # seen: {name: (offset -1..1, width 0..1)}
        now = time.monotonic()
        if self.state == "ARRIVED":
            return 0, 0, None
        if self.target not in seen:
            self.hits = 0
            if self.state in self.TRACKING:       # lost it while closing in: stop first
                self.state, self.since = "LOST", now
            if self.state == "LOST":
                if now - self.since < LOST_PAUSE:
                    return 0, 0, None
                self.state, self.turning, self.since = "SEARCH", True, now
            return self.search(now)           # then look for it, towards the side it was last seen
        offset, width = seen[self.target]
        self.side = 1 if offset >= 0 else -1
        if width >= STOP_WIDTH:
            self.hits += 1
            self.state = "ARRIVED" if self.hits >= ARRIVE_FRAMES else "CHECKING"
            return 0, 0, None
        self.hits = 0
        # hysteresis: once aligning, keep turning until truly centred (CENTER_OK);
        # once driving straight, only stop and realign if it drifts past REALIGN_AT.
        limit = CENTER_OK if self.state == "ALIGN" else REALIGN_AT
        need_align = abs(offset) > limit or abs(offset) + width > EDGE_LIMIT
        if need_align:                # at the side: realign first, without moving forward
            if self.state != "ALIGN":
                self.align_turning, self.align_since = True, now
            elif now - self.align_since >= (ALIGN_ON if self.align_turning else ALIGN_OFF):
                self.align_turning, self.align_since = not self.align_turning, now
            self.state = "ALIGN"
            if not self.align_turning:
                return 0, 0, None
            hold = max(ALIGN_ON - (now - self.align_since), 0.05)
            return TOWARD * ALIGN * self.side, -TOWARD * ALIGN * self.side, hold
        if self.state == "ALIGN":
            self.state, self.center_since = "CENTER_WAIT", now
            return 0, 0, None
        if self.state == "CENTER_WAIT":
            if now - self.center_since < CENTER_WAIT:
                return 0, 0, None
        self.state = "APPROACH"
        return DRIVE, DRIVE, None    # centred: straight ahead, no steering


class Real:
    """Camera + YOLO + Arduino."""
    def __init__(self):
        import serial
        from ultralytics import YOLO
        self.model = YOLO(MODEL)
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            raise RuntimeError("cannot open camera")
        self.ser = serial.Serial(PORT, BAUD, timeout=0.1)
        time.sleep(2)                 # the Uno resets when the port opens
        self.frame, self.out, self.alive = None, (0, 0, 0.0, None, 0), True   # out = left, right, time set, hold, led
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

    def _send(self):                  # repeat the command; stop when its hold time is over or the main loop stalls
        while self.alive:
            left, right, stamp, hold, led = self.out
            if time.time() - stamp >= min(hold or 1.5, 1.5):
                left = right = 0
            self.ser.write(f"{left} {right} {led}\n".encode())
            time.sleep(0.03)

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

    def drive(self, left, right, hold=None, led=False):
        self.out = (left, right, time.time(), hold, int(led))

    def close(self):
        self.alive = False
        for t in self.threads:
            t.join(timeout=1)
        self.ser.write(b"0 0 0\n")
        self.ser.close()
        self.cap.release()


class Monitor:
    """Prints the important values in the terminal."""
    FIELDS = ["time_s", "target", "state", "camera", "detect_ms", "loop_ms",
              "offset", "width", "left", "right"]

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
    # monitor = Monitor()
    running = args.headless       # with a window, the robot waits for space
    if not args.headless:
        cv2.namedWindow("Delivery robot", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Delivery robot", 300, 300)
    try:
        while True:
            frame, seen = robot.see()
            camera = frame is not None
            left, right, hold = brain.step(seen) if camera and running else (0, 0, None)
            cmd = (left, right)
            arrived = brain.state == "ARRIVED"     # LED on while we are at the destination
            robot.drive(left, right, hold, led=arrived)
            state = "NO CAMERA" if not camera else brain.state if running else "PAUSED"
            # monitor.record(brain.target, state, camera, robot.detect_ms, seen, cmd)
            if not camera:            # no picture: show a black one
                frame = np.zeros((480, 640, 3), np.uint8)
                time.sleep(0.05)

            if args.headless:
                if brain.state == "ARRIVED":
                    print(f"Arrived at {brain.target} - LED on")
                    time.sleep(LED_HOLD_S)        # keep the LED lit before the port closes
                    break
            else:
                text = f"target {brain.target}  {state}  {robot.detect_ms:.0f} ms  motors {cmd[0]} {cmd[1]}"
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