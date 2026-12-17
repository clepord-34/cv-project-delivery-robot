// Arduino Uno, 4WD, no-PWM version. Receives "left right\n" from the Pi:
// left/right are 1 (forward), -1 (back) or 0 (off).
// Arduino UNO + two L298N drivers (four DC motor channels)
// Pin mapping follows the existing circuit connections.

const uint8_t FRONT_LEFT_EN   = 5;   // Front driver ENA
const uint8_t FRONT_LEFT_IN1  = 2;   // Front driver IN1
const uint8_t FRONT_LEFT_IN2  = 3;   // Front driver IN2
const uint8_t FRONT_RIGHT_EN  = 9;   // Front driver ENB
const uint8_t FRONT_RIGHT_IN1 = 8;   // Front driver IN3
const uint8_t FRONT_RIGHT_IN2 = 10;  // Front driver IN4

const uint8_t REAR_LEFT_EN    = 6;   // Rear driver ENA
const uint8_t REAR_LEFT_IN1   = 4;   // Rear driver IN1
const uint8_t REAR_LEFT_IN2   = 7;   // Rear driver IN2
const uint8_t REAR_RIGHT_EN   = 11;  // Rear driver ENB
const uint8_t REAR_RIGHT_IN1  = 12;  // Rear driver IN3
const uint8_t REAR_RIGHT_IN2  = 13;  // Rear driver IN4

// Not used here: the EN pins are held HIGH (full power).
const uint8_t DRIVE_SPEED = 160;     // PWM range: 0-255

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
  const uint8_t outs[] = {
    FRONT_LEFT_EN, FRONT_LEFT_IN1, FRONT_LEFT_IN2,
    FRONT_RIGHT_EN, FRONT_RIGHT_IN1, FRONT_RIGHT_IN2,
    REAR_LEFT_EN, REAR_LEFT_IN1, REAR_LEFT_IN2,
    REAR_RIGHT_EN, REAR_RIGHT_IN1, REAR_RIGHT_IN2,
    TRIG};
  for (uint8_t p : outs) pinMode(p, OUTPUT);
  pinMode(ECHO, INPUT);
  digitalWrite(FRONT_LEFT_EN, HIGH);
  digitalWrite(FRONT_RIGHT_EN, HIGH);
  digitalWrite(REAR_LEFT_EN, HIGH);
  digitalWrite(REAR_RIGHT_EN, HIGH);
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
  motor(FRONT_LEFT_IN1, FRONT_LEFT_IN2, stop ? 0 : left);
  motor(REAR_LEFT_IN1, REAR_LEFT_IN2, stop ? 0 : left);
  motor(FRONT_RIGHT_IN1, FRONT_RIGHT_IN2, stop ? 0 : right);
  motor(REAR_RIGHT_IN1, REAR_RIGHT_IN2, stop ? 0 : right);
}
