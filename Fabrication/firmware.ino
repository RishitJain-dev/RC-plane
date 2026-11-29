#include <Arduino.h>
#include <ESP32Servo.h>
#include <AlfredoCRSF.h>

static constexpr int PIN_ESC_PWM      = D1;
static constexpr int PIN_SERVO_LEFT   = D2;
static constexpr int PIN_SERVO_RIGHT  = D3;
static constexpr int PIN_CRSF_RX      = D7;
static constexpr int PIN_CRSF_TX      = D6;

static constexpr int SERVO_CENTER_DEG = 90;
static constexpr int SERVO_MAX_THROW  = 35;
static constexpr int REFLEX_DEG       = 2;    // Slight upward elevon reflex for flying wing pitch stability

static constexpr int ESC_MIN_US       = 1000;
static constexpr int ESC_MAX_US       = 2000;

static constexpr int CH_ROLL          = 1;    // CRSF channel index (1-based: 1=Roll, 2=Pitch, 3=Throttle, 5=Arm)
static constexpr int CH_PITCH         = 2;
static constexpr int CH_THROTTLE      = 3;
static constexpr int CH_ARM           = 5;

HardwareSerial crsfSerial(1);
AlfredoCRSF crsf;

Servo servoLeft;
Servo servoRight;
Servo esc;

int clampInt(int val, int lo, int hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

float rcToNorm(int us) {
  us = clampInt(us, 988, 2012);
  if (abs(us - 1500) < 12) return 0.0f;
  return (us - 1500) / 500.0f;
}

void setup() {
  Serial.begin(115200);
  crsfSerial.begin(CRSF_BAUDRATE, SERIAL_8N1, PIN_CRSF_RX, PIN_CRSF_TX);
  crsf.begin(crsfSerial);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoLeft.setPeriodHertz(50);
  servoRight.setPeriodHertz(50);
  esc.setPeriodHertz(50);

  servoLeft.attach(PIN_SERVO_LEFT, 500, 2500);
  servoRight.attach(PIN_SERVO_RIGHT, 500, 2500);
  esc.attach(PIN_ESC_PWM, ESC_MIN_US, ESC_MAX_US);

  servoLeft.write(SERVO_CENTER_DEG + REFLEX_DEG);
  servoRight.write(SERVO_CENTER_DEG + REFLEX_DEG);
  esc.writeMicroseconds(ESC_MIN_US);
}

void loop() {
  crsf.update();

  bool linkOk = crsf.isLinkUp();
  int rollUs = linkOk ? crsf.getChannel(CH_ROLL) : 1500;
  int pitchUs = linkOk ? crsf.getChannel(CH_PITCH) : 1500;
  int thrUs = linkOk ? crsf.getChannel(CH_THROTTLE) : 988;
  int armUs = linkOk ? crsf.getChannel(CH_ARM) : 988;

  bool armed = linkOk && (armUs > 1500);

  float roll = rcToNorm(rollUs);
  float pitch = rcToNorm(pitchUs);

  // Elevon mixing: pitch moves both surfaces together; roll moves them differentially
  float leftCmd = clampInt((int)((pitch + roll) * SERVO_MAX_THROW), -SERVO_MAX_THROW, SERVO_MAX_THROW);
  float rightCmd = clampInt((int)((pitch - roll) * SERVO_MAX_THROW), -SERVO_MAX_THROW, SERVO_MAX_THROW);

  int leftAngle = clampInt(SERVO_CENTER_DEG + REFLEX_DEG + (int)leftCmd, 15, 165);
  int rightAngle = clampInt(SERVO_CENTER_DEG + REFLEX_DEG - (int)rightCmd, 15, 165);

  servoLeft.write(leftAngle);
  servoRight.write(rightAngle);

  int throttleOut = ESC_MIN_US;
  if (armed) {
    float thrNorm = clampInt(thrUs, 988, 2012);
    throttleOut = map((long)thrNorm, 988L, 2012L, (long)ESC_MIN_US, (long)ESC_MAX_US);
    throttleOut = clampInt(throttleOut, ESC_MIN_US, ESC_MAX_US);
  }

  esc.writeMicroseconds(throttleOut);
}