//=================================================================================================
//  Motor output. Angles are floats and servos are driven in microseconds, so the antenna moves
//  in fine steps instead of whole degrees. 180-degree servo pairs flip over to cover the rear
//  hemisphere with hysteresis, so a craft near the flip line does not swing the antenna around.
//=================================================================================================
#include "aat.h"

#if defined(_MOBASERVO) || defined(_MOBASTEP)
  #include <MobaTools.h>
#endif
#if defined(_ESPSERVO)
  #include <ESP32Servo.h>
#endif
#if defined(_ACCELSTEP)
  #include <AccelStepper.h>
#endif

float motorAz = 90, motorEl = 0;

#if defined(_MOBASERVO)
  static MoToServo azServo, elServo;
#elif defined(_ESPSERVO)
  static Servo azServo, elServo;
#elif defined(_MOBASTEP)
  static MoToStepper *azStepper = nullptr, *elStepper = nullptr;
#elif defined(_ACCELSTEP)
  static AccelStepper *azStepper = nullptr, *elStepper = nullptr;
#endif

static bool     flipped = false;
static float    lastAzW = -999, lastElW = -999;
static uint32_t jogUntil = 0;

// non-blocking test sweep
static const float testSeq[][2] = {{0, 0}, {90, 0}, {90, 90}, {90, 180}, {90, 0}, {180, 0}, {-1, -1}};
static int      testStep = -1;
static uint32_t testMs = 0;

static float wrap360f(float a)
{
  while (a < 0) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

static uint16_t toUs(float deg, float span, int32_t minUs, int32_t maxUs)
{
  float us = minUs + (maxUs - minUs) * (deg / span);
  float lo = min(minUs, maxUs), hi = max(minUs, maxUs);
#if defined(_MOBASERVO)
  lo = max(lo, 550.0f);    // MobaTools treats 550..2600 as microseconds
  hi = min(hi, 2600.0f);
#endif
  return (uint16_t)lroundf(constrain(us, lo, hi));
}

static void writeOut(float az, float el, bool force)
{
  if (!force && fabsf(az - lastAzW) < cfg.deadband_deg && fabsf(el - lastElW) < cfg.deadband_deg) return;
  lastAzW = az;
  lastElW = el;
  motorAz = az;
  motorEl = el;
  float azSpan = cfg.az360 ? 360.0f : 180.0f;
#if defined(_MOBASERVO)
  azServo.setSpeed(cfg.servo_speed);
  elServo.setSpeed(cfg.servo_speed);
  azServo.write(toUs(az, azSpan, cfg.az_min_us, cfg.az_max_us));
  elServo.write(toUs(el, 180.0f, cfg.el_min_us, cfg.el_max_us));
#elif defined(_ESPSERVO)
  azServo.writeMicroseconds(toUs(az, azSpan, cfg.az_min_us, cfg.az_max_us));
  elServo.writeMicroseconds(toUs(el, 180.0f, cfg.el_min_us, cfg.el_max_us));
#elif defined(_MOBASTEP)
  azStepper->writeSteps(lroundf(az * cfg.st_steps_rev / 360.0f));
  elStepper->writeSteps(lroundf(el * cfg.st_steps_rev / 360.0f));
#elif defined(_ACCELSTEP)
  azStepper->moveTo(lroundf(az * cfg.st_steps_rev / 360.0f));
  elStepper->moveTo(lroundf(el * cfg.st_steps_rev / 360.0f));
#endif
}

// az, el in the tracker (servo) frame, degrees. az: 0 = left, az_mid_front = straight ahead
static void moveMotorsInternal(float az, float el, bool force)
{
  az = wrap360f(az);
  if (!cfg.az360) {
    // 180 deg azimuth servo: reach behind by flipping elevation over the top
    float h = max(0.0f, cfg.flip_hyst);
    if (!flipped && az > 180.0f + h && az < 360.0f - h) flipped = true;
    else if (flipped && az > h && az < 180.0f - h) flipped = false;
    if (flipped) {
      az = wrap360f(az - 180.0f);
      el = 180.0f - el;
    }
    if (az > 270.0f) az -= 360.0f;     // just left of 0 -> clamp to 0, not 180
  }
  float azSpan = cfg.az360 ? 360.0f : 180.0f;
  if (cfg.rev_az) az = azSpan - az;
  if (cfg.rev_el) el = 180.0f - el;
  az = constrain(az, (float)cfg.min_az, (float)cfg.max_az);
  el = constrain(el, (float)min(cfg.min_el, cfg.max_el), (float)max(cfg.min_el, cfg.max_el));
  writeOut(az, el, force);
}

void moveMotors(float az, float el) { moveMotorsInternal(az, el, true); }

void pointMotors(float worldAz, float el, float boxHdg)
{
  if (motorsBusy()) return;
  el = constrain(el, (float)cfg.min_el, (float)cfg.max_el);
  float ourAz = wrap360f(worldAz - boxHdg + cfg.az_mid_front);   // world -> tracker frame
  moveMotorsInternal(ourAz, el, false);
}

void jogMotors(float az, float el)
{
  jogUntil = millis() + 15000;
  testStep = -1;
  // jog is in raw servo frame (0..180 / 0..360), no flip, no reverse, so limits can be calibrated
  writeOut(az, el, true);
}

void startMotorTest()
{
  testStep = 0;
  testMs = 0;
}

bool motorsBusy() { return testStep >= 0 || (jogUntil && (int32_t)(jogUntil - millis()) > 0); }

void testMotors() { startMotorTest(); }

void motorsSetup()
{
#if defined(_MOBASERVO)
  // We write microseconds; MobaTools clamps them to the attach() range (default 700-2300),
  // so attach with the widest range it supports and let the settings decide the limits.
  azServo.attach(cfg.az_pin, 550, 2600);
  elServo.attach(cfg.el_pin, 550, 2600);
#elif defined(_ESPSERVO)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  azServo.setPeriodHertz(50);
  elServo.setPeriodHertz(50);
  azServo.attach(cfg.az_pin, 400, 2600);
  elServo.attach(cfg.el_pin, 400, 2600);
#elif defined(_MOBASTEP)
  azStepper = new MoToStepper(cfg.st_steps_rev, STEPDIR);
  elStepper = new MoToStepper(cfg.st_steps_rev, STEPDIR);
  azStepper->attach(cfg.az_pulse_pin, cfg.az_dir_pin);
  elStepper->attach(cfg.el_pulse_pin, cfg.el_dir_pin);
  azStepper->setSpeedSteps(cfg.st_speed * 10, cfg.st_steps_rev / 4);
  elStepper->setSpeedSteps(cfg.st_speed * 10, cfg.st_steps_rev / 4);
#elif defined(_ACCELSTEP)
  azStepper = new AccelStepper(AccelStepper::DRIVER, cfg.az_pulse_pin, cfg.az_dir_pin);
  elStepper = new AccelStepper(AccelStepper::DRIVER, cfg.el_pulse_pin, cfg.el_dir_pin);
  azStepper->setMaxSpeed(cfg.st_speed);
  azStepper->setAcceleration(cfg.st_accel);
  elStepper->setMaxSpeed(cfg.st_speed);
  elStepper->setAcceleration(cfg.st_accel);
#endif
  Serial.printf("Motors attached az pin %d el pin %d\n", cfg.az_pin, cfg.el_pin);
  if (cfg.test_motors) startMotorTest();
  else moveMotors(cfg.az_mid_front, cfg.el_start);
}

void motorsLoop()
{
#if defined(_ACCELSTEP)
  azStepper->run();
  elStepper->run();
#endif
  if (testStep >= 0 && millis() - testMs > 2500) {
    testMs = millis();
    if (testSeq[testStep][0] < 0) {
      testStep = -1;
      moveMotors(cfg.az_mid_front, cfg.el_start);
      Serial.println("Motor test done");
    } else {
      Serial.printf("Motor test: az %.0f el %.0f\n", testSeq[testStep][0], testSeq[testStep][1]);
      writeOut(testSeq[testStep][0], testSeq[testStep][1], true);
      testStep++;
    }
  }
  if (jogUntil && (int32_t)(jogUntil - millis()) <= 0) jogUntil = 0;
}

//------------------------------------------- steppers: mid-front --------------------------------
void midfrontAdjust(bool active)
{
#if defined(_MOBASTEP)
  if (active) { azStepper->setSpeedSteps(10000); azStepper->rotate(1); }
  else { azStepper->stop(); azStepper->setSpeedSteps(cfg.st_speed * 10, cfg.st_steps_rev / 4); }
#elif defined(_ACCELSTEP)
  if (active) azStepper->move(cfg.st_steps_rev / 72);   // 5 degrees per call
#else
  (void)active;
#endif
}

void midfrontSet()
{
#if defined(_MOBASTEP)
  azStepper->setZero(-(long)cfg.az_mid_front * cfg.st_steps_rev / 360);
#elif defined(_ACCELSTEP)
  azStepper->setCurrentPosition(lroundf(cfg.az_mid_front * cfg.st_steps_rev / 360.0f));
#endif
  phase = PH_SET_HOME;
  logScreenPrintln("Midfront set");
}
