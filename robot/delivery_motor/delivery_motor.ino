// Arduino Uno: receives "left right\n" (-255..255) from the Pi, drives the L298N.
const int IN1 = 7, IN2 = 8;              // left motor
const int IN3 = 9, IN4 = 10;             // right motor
const int ENA = 5, ENB = 6;              // speed (PWM). Remove the ENA/ENB jumpers
const int TRIG = A0, ECHO = A1;         // HC-SR04
const bool USE_SONAR = false;            // set false if no sensor is fitted
const int STOP_CM = 20;

int left = 0, right = 0;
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

bool blocked() {
  if (!USE_SONAR) return false;
  digitalWrite(TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long us = pulseIn(ECHO, HIGH, 20000);   // 0 means no echo
  return us > 0 && us / 58 < STOP_CM;
}

void setup() {
  int outs[] = {IN1, IN2, IN3, IN4, ENA, ENB, TRIG};
  for (int p : outs) pinMode(p, OUTPUT);
  pinMode(ECHO, INPUT);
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
      int l, r;
      if (sscanf(buf, "%d %d", &l, &r) == 2) { left = l; right = r; lastCmd = millis(); }
      len = 0;
    } else if (len < sizeof(buf) - 1) buf[len++] = c;
  }
  if (millis() - lastCmd > 500) left = right = 0;    // Pi went silent

  bool forward = left + right > 0;                   // turning in place stays allowed
  bool stop = forward && blocked();
  motor(0, IN1, IN2, ENA, stop ? 0 : left);
  motor(1, IN3, IN4, ENB, stop ? 0 : right);

  // kickstart the motors to overcome static friction, then reduce to the commanded speed
  // Search pulses: each pulse starts from standstill, so it gets the kick. Keep the Pi's
  // SEARCH_ON longer than KICK_MS, otherwise the kick alone decides how far a pulse turns.
  // motor(0, IN1, IN2, ENA, kick(0, stop ? 0 : left));
  // motor(1, IN3, IN4, ENB, kick(1, stop ? 0 : right));
  delay(30);
}