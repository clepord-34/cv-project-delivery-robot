// Arduino Uno, no-PWM version. Receives "left right\n" from the Pi:
// left/right are 1 (forward), -1 (back) or 0 (off).
const int IN1 = 7, IN2 = 8;              // left motor
const int IN3 = 9, IN4 = 10;             // right motor
const int ENA = 5, ENB = 6;              // held HIGH (full power), same wiring as before
const int TRIG = A0, ECHO = A1;          // HC-SR04
const bool USE_SONAR = false;            // set true if the sensor is fitted
const int STOP_CM = 20;

int left = 0, right = 0;
unsigned long lastCmd = 0;
char buf[24];
byte len = 0;

void motor(int a, int b, int dir) {
  digitalWrite(a, dir > 0);
  digitalWrite(b, dir < 0);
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
  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
  Serial.begin(115200);
}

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

  bool stop = left + right > 0 && blocked();   // turning in place stays allowed
  motor(IN1, IN2, stop ? 0 : left);
  motor(IN3, IN4, stop ? 0 : right);
}
