"""Delivery robot brain - LAPTOP TEST VERSION (no Arduino, no Raspberry Pi needed).

The decision logic (Brain) is the same code as on the robot. Only the hardware is replaced:
  camera   -> your laptop webcam, a video file or a single image
  motors   -> two bars drawn on the video (and printed with --monitor)
  LED      -> a virtual LED drawn in the top-right corner (also printed in the terminal)

  python robot.py B                       webcam 0, deliver to marker B
  python robot.py B --source 1            second webcam
  python robot.py B --source clip.mp4     video file (loops when it ends)
  python robot.py B --source photo.jpg    a single image (frame never changes)
  python robot.py B --headless            no window, exits when "arrived"
  python robot.py B --monitor             print the values twice a second

Keys: space = go/stop, a-e = pick target, q = quit
Tip: hold a printed marker in front of the webcam and move it closer until it fills
50% of the frame width - the virtual LED then lights up.
"""
import argparse, os, time
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "marker_yolo_ncnn_model")
FALLBACK = os.path.join(HERE, "marker_yolo.pt")   # used if the ncnn package is not installed on this laptop

# ---- tune these (same meaning as on the real robot) ----
CONF, IMGSZ = 0.50, 256
DRIVE, TURN, SEARCH = 150, 100, 100    # PWM, 0-255
STOP_WIDTH = 0.50                     # arrived when marker fills % of frame width
ARRIVE_FRAMES = 3
CENTERED = 0.35                       # |offset| above this: turn in place before driving
ALIGN = 100                            # PWM for that turn
SEARCH_ON, SEARCH_OFF = 0.20, 1.00    # searching pulses: turn this long (s), then stand still and look
LOST_PAUSE = 1.0                      # target lost while closing in: stand still this long (s) before searching
IMAGE_EXT = (".jpg", ".jpeg", ".png", ".bmp", ".webp")


class Brain:
    """Turns what is seen into (left, right, hold): motor speeds, and for how many
    seconds they should last (None = until the next command)."""
    TRACKING = ("ALIGN", "APPROACH", "CHECKING")

    def __init__(self, target):
        self.reset(target)

    def reset(self, target):
        self.target, self.hits, self.side, self.state = target, 0, 1, "SEARCH"
        # LOST: when the target was lost. SEARCH: when the current turn / look phase began.
        self.turning, self.since = True, time.monotonic()

    def search(self, now):            # pulse: turn a little, stand still and look, repeat
        if now - self.since >= (SEARCH_ON if self.turning else SEARCH_OFF):
            self.turning, self.since = not self.turning, now
        if not self.turning:
            return 0, 0, None
        hold = max(SEARCH_ON - (now - self.since), 0.05)   # the turn ends on time even if the loop is slow
        return SEARCH * self.side, -SEARCH * self.side, hold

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
        if abs(offset) > CENTERED:    # at the side: realign first, without moving forward
            self.state = "ALIGN"
            return ALIGN * self.side, -ALIGN * self.side, None
        self.state = "APPROACH"
        turn = int(TURN * offset)
        return DRIVE + turn, DRIVE - turn, None



def load_model(path, fallback=None):
    """Load YOLO and run one dummy prediction, so a broken model fails here with a clear message."""
    from ultralytics import YOLO
    for p in [path] + ([fallback] if fallback else []):
        try:
            model = YOLO(p)
            model.predict(np.zeros((IMGSZ, IMGSZ, 3), np.uint8), imgsz=IMGSZ, verbose=False)
            print(f"Model loaded: {os.path.basename(p)}")
            return model
        except Exception as e:
            print(f"Could not use {os.path.basename(p)}: {e}")
    raise RuntimeError("no model could be loaded")


class Laptop:
    """Camera/video/image + YOLO, with a virtual robot (motors + LED) instead of the Arduino."""
    def __init__(self, source):
        self.model = load_model(MODEL, FALLBACK)
        self.still, self.cap, self.frame_dt, self.next_t = None, None, 0.0, 0.0
        if str(source).isdigit():
            self.cap = cv2.VideoCapture(int(source))
        elif os.path.isfile(source) and source.lower().endswith(IMAGE_EXT):
            self.still = cv2.imread(source)
            if self.still is None:
                raise RuntimeError(f"cannot read image {source}")
        elif os.path.isfile(source):
            self.cap = cv2.VideoCapture(source)
            fps = self.cap.get(cv2.CAP_PROP_FPS)
            self.frame_dt = 1 / fps if fps and fps > 1 else 1 / 30   # play video files at their own speed
        else:
            raise RuntimeError(f"source not found: {source}")
        if self.cap is not None and not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera/video: {source}")
        self.detect_ms = 0.0
        self.out = (0, 0, 0.0, None, 0)       # same layout as the real robot: left, right, time set, hold, led
        self.led = False

    def _read(self):
        if self.still is not None:
            return self.still.copy()
        if self.frame_dt:                     # video file: keep real-time speed
            time.sleep(max(self.next_t - time.time(), 0))
            self.next_t = time.time() + self.frame_dt
        ok, f = self.cap.read()
        if not ok and self.frame_dt:          # end of the video: start again
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, f = self.cap.read()
        return f if ok else None

    def see(self):
        frame = self._read()
        if frame is None:
            return None, {}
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
        if led != self.led:
            print("*** LED ON  - arrived! ***" if led else "LED off", flush=True)
        self.led = led
        self.out = (left, right, time.time(), hold, int(led))

    def draw(self, frame):
        """Draw the virtual hardware on the picture: motor bars (bottom) and LED (top right)."""
        h, w = frame.shape[:2]
        left, right = self.out[0], self.out[1]
        for i, (name, v) in enumerate((("L", left), ("R", right))):
            x = 20 + i * 50                                   # bar grows up for forward, down for reverse
            mid, span = h - 90, 60
            cv2.rectangle(frame, (x, mid - span), (x + 30, mid + span), (90, 90, 90), 1)
            tip = mid - int(span * v / 255)
            cv2.rectangle(frame, (x, min(mid, tip)), (x + 30, max(mid, tip)),
                          (0, 200, 255) if v >= 0 else (0, 120, 255), -1)
            cv2.putText(frame, f"{name} {v}", (x - 4, h - 12), 0, 0.5, (255, 255, 255), 1)
        c = (w - 40, 45)
        cv2.circle(frame, c, 22, (0, 0, 255) if self.led else (60, 60, 60), -1)
        cv2.circle(frame, c, 22, (255, 255, 255), 2)
        cv2.putText(frame, "LED ON" if self.led else "LED off", (w - 105, 90), 0, 0.6,
                    (0, 0, 255) if self.led else (200, 200, 200), 2)

    def close(self):
        if self.cap is not None:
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
    p.add_argument("--source", default="0", help="webcam number, video file or image file (default 0)")
    p.add_argument("--monitor", action="store_true", help="print the values in the terminal")
    args = p.parse_args()

    brain = Brain(args.target)
    robot = Laptop(args.source)
    monitor = Monitor() if args.monitor else None
    running = args.headless       # with a window, the robot waits for space
    if not args.headless:
        cv2.namedWindow("Delivery robot (laptop test)", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Delivery robot (laptop test)", 640, 480)
        print("Window open: press SPACE to start, a-e to pick a target, q to quit.")
    try:
        while True:
            frame, seen = robot.see()
            camera = frame is not None
            left, right, hold = brain.step(seen) if camera and running else (0, 0, None)
            cmd = (left, right)
            arrived = brain.state == "ARRIVED"     # LED on while we are at the destination
            robot.drive(left, right, hold, led=arrived)
            state = "NO CAMERA" if not camera else brain.state if running else "PAUSED"
            if monitor:
                monitor.record(brain.target, state, camera, robot.detect_ms, seen, cmd)
            if not camera:            # no picture: show a black one
                frame = np.zeros((480, 640, 3), np.uint8)
                time.sleep(0.05)

            if args.headless:
                if brain.state == "ARRIVED":
                    print(f"Arrived at {brain.target} - LED on")
                    break
            else:
                text = f"target {brain.target}  {state}  {robot.detect_ms:.0f} ms  motors {cmd[0]} {cmd[1]}"
                cv2.putText(frame, text, (10, 25), 0, 0.6, (255, 255, 255), 2)
                robot.draw(frame)
                cv2.imshow("Delivery robot (laptop test)", frame)
                key = chr(cv2.waitKey(1) & 0xFF)
                if key == "q":
                    break
                elif key == " ":
                    running = not running
                elif key in "abcde":
                    brain.reset(key.upper())
    except KeyboardInterrupt:
        pass
    finally:
        robot.drive(0, 0)
        robot.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
