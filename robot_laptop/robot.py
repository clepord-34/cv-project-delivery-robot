"""Delivery robot brain (runs on a laptop, with the Arduino and camera on USB).

  python robot.py B            deliver to marker B
  add --headless to run without a window
  add --port COM3 to choose the Arduino port (default: found automatically)
  add --camera 0 to choose the camera (default: USB camera first, then built-in)

Keys: space = go/stop, a-e = pick target, q = quit

Values are printed in the terminal, twice a second and on every state change:
  time_s, target, state, camera (1 = ok), detect_ms (YOLO time), loop_ms,
  offset (-1 left .. 1 right), width (share of frame), left, right (motor command)
"""
import argparse, os, sys, threading, time
import cv2
import numpy as np

# ---- tune these on the real robot ----
BAUD = 115200
MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "marker_yolo.pt")
CONF, IMGSZ = 0.50, 512
DRIVE, TURN, SEARCH = 255, 255, 255    # PWM, 0-255
STOP_WIDTH = 0.60                     # arrived when marker fills % of frame width
ARRIVE_FRAMES = 3
CENTERED = 0.35                       # |offset| above this: turn in place before driving
ALIGN = 185                            # PWM for that turn; raise it if the wheels stall


class Brain:
    """Turns what is seen into (left, right) motor speeds."""
    def __init__(self, target):
        self.reset(target)

    def reset(self, target):
        self.target, self.hits, self.side, self.state = target, 0, 1, "SEARCH"

    def step(self, seen):             # seen: {name: (offset -1..1, width 0..1)}
        if self.state == "ARRIVED":
            return 0, 0
        if self.target not in seen:
            self.hits = 0
            self.state = "SEARCH"
            return SEARCH * self.side, -SEARCH * self.side
        offset, width = seen[self.target]
        self.side = 1 if offset >= 0 else -1
        if width >= STOP_WIDTH:
            self.hits += 1
            self.state = "ARRIVED" if self.hits >= ARRIVE_FRAMES else "CHECKING"
            return 0, 0
        self.hits = 0
        if abs(offset) > CENTERED:    # at the side: face it first, without moving forward
            self.state = "ALIGN"
            return -ALIGN * self.side, ALIGN * self.side
        self.state = "APPROACH"
        turn = int(TURN * offset)
        return DRIVE + turn, DRIVE - turn


def find_port():
    """Returns the serial port of the Arduino."""
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    # USB vendor IDs: Arduino (2341, 2A03), CH340 clones (1A86), CP210x (10C4), FTDI (0403)
    found = [p.device for p in ports if p.vid in (0x2341, 0x2A03, 0x1A86, 0x10C4, 0x0403)]
    if len(found) == 1:
        return found[0]
    listed = "".join(f"\n  {p.device}  {p.description}" for p in ports) or "\n  (none)"
    problem = "more than one possible Arduino" if found else "Arduino not found"
    raise RuntimeError(f"{problem}. Pick one with --port. Serial ports:{listed}")


def open_camera(index=None):
    """Opens the chosen camera, or the first one that gives a picture."""
    backend = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
    for i in ((1, 2, 0) if index is None else (index,)):
        cap = cv2.VideoCapture(i, backend)
        for _ in range(20):           # some webcams need a moment to start
            if cap.isOpened() and cap.read()[0]:
                print(f"Camera: {i}", flush=True)
                return cap
            time.sleep(0.1)
        cap.release()
    raise RuntimeError("cannot open camera (try --camera 0, 1 or 2)")


class Real:
    """Camera + YOLO + Arduino."""
    def __init__(self, port=None, camera=None):
        import serial
        from ultralytics import YOLO
        self.model = YOLO(MODEL)
        self.cap = open_camera(camera)
        port = port or find_port()
        print(f"Arduino: {port}", flush=True)
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        time.sleep(2)                 # the Uno resets when the port opens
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

    def _send(self):                  # repeat the command; stop if the main loop stalls
        while self.alive:
            left, right = self.cmd if time.time() - self.stamp < 1.5 else (0, 0)
            self.ser.write(f"{left} {right}\n".encode())
            time.sleep(0.1)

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

    def drive(self, left, right):
        self.cmd, self.stamp = (left, right), time.time()

    def close(self):
        self.alive = False
        for t in self.threads:
            t.join(timeout=1)
        self.ser.write(b"0 0\n")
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
    p.add_argument("--port")
    p.add_argument("--camera", type=int)
    args = p.parse_args()

    brain = Brain(args.target)
    robot = Real(args.port, args.camera)
    monitor = Monitor()
    running = args.headless       # with a window, the robot waits for space
    if not args.headless:
        cv2.namedWindow("Delivery robot", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Delivery robot", 960, 720)
    try:
        while True:
            frame, seen = robot.see()
            camera = frame is not None
            cmd = brain.step(seen) if camera and running else (0, 0)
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
