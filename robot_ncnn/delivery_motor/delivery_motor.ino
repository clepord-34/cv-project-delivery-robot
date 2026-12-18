// Arduino Uno: receives "left right led\n" from the Pi (motors -255..255, led 0/1), drives the L298N
// and the arrival LED. The old two-number form "left right\n" still works (LED unchanged).
const int IN1 = 7, IN2 = 8;              // left motor
const int IN3 = 9, IN4 = 10;             // right motor
const int ENA = 5, ENB = 6;              // speed (PWM). Remove the ENA/ENB jumpers
const int LED = 13;                      // arrival LED: the Uno's built-in LED, or an external LED + 220 ohm resistor to GND

int left = 0, right = 0;
bool ledOn = false;
unsigned long lastCmd = 0;
char buf[20];
byte len = 0;

// Short active brake (both inputs HIGH) when a motor is told to stop, so a pause is a real
// stop and a search pulse ends crisply instead of coasting on. Set BRAKE_MS to 0 to disable.
const unsigned long BRAKE_MS = 80;       // tune: 40-150
int lastSpeed[2] = {0, 0};
bool braking[2] = {false, false};
unsigned long brakeStart[2];

void motor(int i, int a, int b, int en, int speed) {
  if (speed == 0 && lastSpeed[i] != 0 && BRAKE_MS > 0) { braking[i] = true; brakeStart[i] = millis(); }
  if (speed != 0) braking[i] = false;
  lastSpeed[i] = speed;

  if (braking[i] && millis() - brakeStart[i] < BRAKE_MS) {
    digitalWrite(a, HIGH);
    digitalWrite(b, HIGH);
    analogWrite(en, 255);
    return;
  }
  braking[i] = false;
  digitalWrite(a, speed > 0);
  digitalWrite(b, speed < 0);
  analogWrite(en, min(abs(speed), 255));
}

void setup() {
  int outs[] = {IN1, IN2, IN3, IN4, ENA, ENB};
  for (int p : outs) pinMode(p, OUTPUT);
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);
  Serial.begin(115200);
}

// const unsigned long KICK_MS = 255;   // tune: 50-200
// int lastDir[2] = {0, 0};
// unsigned long kickStart[2];

// // kick() is a hack to overcome static friction. It returns 255 for the first KICK_MS milliseconds after a direction change, then returns the commanded speed. This is only needed if the robot is heavy or the motors are weak.
// int kick(int i, int speed) {
//   int dir = (speed > 0) - (speed < 0);
//   if (dir != lastDir[i]) { lastDir[i] = dir; kickStart[i] = millis(); }
//   if (dir != 0 && millis() - kickStart[i] < KICK_MS) return dir * 255;
//   return speed;
// }

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      buf[len] = 0;
      int l, r, d;
      int n = sscanf(buf, "%d %d %d", &l, &r, &d);
      if (n >= 2) {
        left = l; right = r; lastCmd = millis();
        if (n == 3) ledOn = (d != 0);
      }
      len = 0;
    } else if (len < sizeof(buf) - 1) buf[len++] = c;
  }
  if (millis() - lastCmd > 500) left = right = 0;    // Pi went silent (motors stop; the LED keeps its last state)
  digitalWrite(LED, ledOn);

  // Kick is disabled: pulses run at exactly the speed the Pi sends.
  // If the wheels stall at the start of a pulse, raise SEARCH/ALIGN in robot.py (or re-enable kick()).
  motor(0, IN1, IN2, ENA, left);
  motor(1, IN3, IN4, ENB, right);
  // motor(0, IN1, IN2, ENA, kick(0, left));
  // motor(1, IN3, IN4, ENB, kick(1, right));
  delay(30);
}