# Delivery robot (laptop version, no Raspberry Pi)

## Connect
- Arduino Uno to the laptop with its USB cable.
- Camera to the laptop.
- Motor wiring and motor power stay the same.

## Install (once)
Install Python 3, then in this folder:

    pip install -r requirements.txt

## Run
Close the Arduino IDE Serial Monitor first, because only one program can use the port.

    python robot.py B

Click the video window, then press space to go or stop, a-e to pick a target, q to quit.

On Mac or Linux, use `python3` and `pip3` if `python` or `pip` is not found.

## If something goes wrong
- Wrong camera: `python robot.py B --camera 0` (or 1, 2).
- Arduino not found: `python robot.py B --port COM3` (Windows), `/dev/ttyACM0` or
  `/dev/ttyUSB0` (Linux), `/dev/cu.usbmodem...` (Mac). The error lists the ports.
- "Permission denied" on Linux: `sudo usermod -aG dialout $USER`, then log out and in.
- Camera blocked on Mac: allow Terminal under System Settings > Privacy & Security > Camera.

With `--headless` the robot starts moving immediately. Press Ctrl+C to stop it.
