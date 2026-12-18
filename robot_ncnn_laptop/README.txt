Delivery robot - LAPTOP TEST VERSION (ncnn model)
=================================================
Runs the exact same Brain (search / align / approach / arrive) as the robot, but with no
Arduino and no Raspberry Pi. Motors and LED are virtual and drawn on the video.

Setup (once)
    python -m venv venv
    venv\Scripts\activate          (Windows)      source venv/bin/activate   (Mac/Linux)
    pip install -r requirements.txt

If the "ncnn" package will not install on your Python version, the script prints a message and
automatically falls back to marker_yolo.pt, so you can still test the logic.

Run
    python robot.py B                       webcam 0, go to marker B (press SPACE to start)
    python robot.py B --source 1            another webcam
    python robot.py B --source clip.mp4     a video file (loops)
    python robot.py B --source photo.jpg    a single photo
    python robot.py B --headless            no window; prints "Arrived at B" and exits
    python robot.py B --monitor             also print the values in the terminal

Keys: SPACE = go/stop, a-e = choose target, q = quit

What you see
    green boxes   detected markers
    L / R bars    left / right motor command (up = forward, down = reverse)
    LED circle    turns RED when the robot has "arrived" (marker fills 50% of the frame width
                  for 3 frames). The terminal also prints "*** LED ON - arrived! ***".

Testing arrival: hold the marker (printed or on a phone) in front of the webcam and bring it
closer until it fills half the picture. Press a-e to switch targets and test the others.

The tuning numbers at the top of robot.py (STOP_WIDTH, CENTERED, ...) match the robot version.
