// ==========================================================================
//  16-channel line follower - RP2040 dual-core port
//
//  Core 0: sensors -> PID -> motors -> junction/plan logic (hot loop)
//  Core 1: OLED rendering + button polling (all the slow I2C work)
//
//  The OLED sits alone on I2C1 (Wire1) so a 128x64 frame push never stalls
//  the control loop, and I2C0 (Wire) stays free for an MPU-6500.
//
//  Build: earlephilhower arduino-pico core.
// ==========================================================================

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <EEPROM.h>
#include <Servo.h>
#include <Wire.h>
#include <hardware/adc.h>
#include <hardware/gpio.h>
#include <hardware/sync.h>

// ================= PINS ====================
// MUX S0..S3 must stay on four CONSECUTIVE GPIOs (10,11,12,13) so the whole
// channel number can be written in one register store - see MUX_SHIFT below.
// Moving them means updating MUX_SHIFT to match.
const int s0Pin = 10, s1Pin = 11, s2Pin = 12, s3Pin = 13;

// ADC lives only on GPIO26..28, so the MUX output must land there.
const int analogZPin = 28; // MUX SIG/COM -> ADC2. MUX EN tied to GND.

// BTN1 = UP | BTN2 = DOWN | BTN3 = SELECT/EDIT | BTN4 = BACK/STOP
#define BTN_START 16
#define BTN_MENU 17
#define BTN_SET 18
#define BTN_STOP 19

// A4950: IN1/IN2 per motor, both PWM. GPIO6/7 share a PWM slice, as do 8/9,
// which is fine because both halves of a motor run at the same frequency.
#define L_IN1 6
#define L_IN2 7
#define R_IN1 8
#define R_IN2 9

// OLED on I2C1 - dedicated bus, nothing else on it.
#define OLED_SDA 2
#define OLED_SCL 3
#define OLED_ADDR 0x3C

// I2C0 left free for a future IMU.
#define IMU_SDA 4
#define IMU_SCL 5

#define FAN_PIN 14
#define SERVO_PIN 15

// ================= A4950 DRIVER ============
const int PWM_FREQ = 20000; // 20 kHz -> above audible range
const int PWM_MAX = 255;    // matches pct2pwm()

class A4950 {
public:
  A4950(int in1, int in2, int dir = 1) : _in1(in1), _in2(in2), _dir(dir) {}

  void begin() {
    pinMode(_in1, OUTPUT);
    pinMode(_in2, OUTPUT);
    brake();
  }

  // speed: -255..255. Slow-decay (brake) PWM: hold one input high, PWM the
  // other inverted. More linear speed response than fast decay.
  void drive(int speed) {
    speed = constrain(speed, -PWM_MAX, PWM_MAX) * _dir;
    if (speed >= 0) {
      analogWrite(_in1, PWM_MAX);
      analogWrite(_in2, PWM_MAX - speed);
    } else {
      analogWrite(_in2, PWM_MAX);
      analogWrite(_in1, PWM_MAX + speed);
    }
  }

  void brake() {
    analogWrite(_in1, PWM_MAX);
    analogWrite(_in2, PWM_MAX);
  }
  void coast() {
    analogWrite(_in1, 0);
    analogWrite(_in2, 0);
  }

  void setDir(int d) { _dir = (d < 0) ? -1 : 1; }
  int getDir() const { return _dir; }

private:
  int _in1, _in2, _dir;
};

A4950 motorL(L_IN1, L_IN2, 1);
A4950 motorR(R_IN1, R_IN2, 1);
Servo arm;

Adafruit_SSD1306 oled(128, 64, &Wire1, -1);
bool oledOk = false;

// ================= CONFIG ==================
struct PidProfile {
  float kp, ki, kd;
};

PidProfile pidProf[5] = {
    {2.0, 0.000, 10}, // PID 1 - smooth
    {3.0, 0.000, 18}, // PID 2
    {4.5, 0.001, 30}, // PID 3 - default
    {6.0, 0.002, 45}, // PID 4
    {8.0, 0.005, 60}  // PID 5 - aggressive
};

// Tuning values: core 1 edits them from the menu, core 0 reads them in the
// control loop. All are single words, so no lock is needed - the worst case
// is core 0 using the previous value for one iteration.
volatile uint8_t activePid = 2; // 0..4
volatile uint8_t baseSpeed = 70; // % default follow speed
volatile uint8_t rotSpeed = 85;  // % rotation speed for turns
uint8_t driveSpd1 = 55;
uint8_t driveSpd2 = 85;
uint8_t accelStep = 10;
volatile int threshold = 2048; // raw ADC cutoff before calibration
volatile bool lineIsDark = true;
volatile int8_t motorLdir = 1;
volatile int8_t motorRdir = 1;

// ---- Control loop rate ----
// 1 kHz. The 16-channel scan costs ~110 us with direct ADC access, so the
// loop spends most of the period idle - deliberately. A fixed period is what
// makes Kd meaningful: it multiplies the change in error between iterations,
// so a drifting rate would quietly retune the robot.
const uint32_t CONTROL_PERIOD_US = 1000;

// ---- Straight-line burst ramping ----
// On a straight, stable section the robot briefly overspeeds, drops back to
// the set speed, then bursts again. Short bursts add distance without
// letting the extra momentum build up into an overshoot at the next corner.
// burstBoost = 0 disables the whole feature.
volatile uint8_t burstBoost = 25; // % added to follow speed during a burst
const uint16_t BURST_MS = 100;    // length of the boosted burst
const uint16_t CRUISE_MS = 200;   // set-speed gap between bursts
const uint16_t STABLE_HOLD_MS = 120; // stability required before bursting

// A burst is only allowed while the line is genuinely straight underneath:
// the robot must be near-centred AND the error must stay inside a narrow
// band for the whole hold period.
const float STABLE_ERR_ABS = 14.0f; // |error| considered "centred"
const float STABLE_BAND = 10.0f;    // peak-to-peak error allowed while calm
const int BURST_EDGE_GUARD = 2;     // outer sensors this far in kill the burst

// ---- Switchback / hairpin ----
// A fold tighter than 90 degrees cannot be taken with differential steering:
// the wheelbase will not arc that tightly. When the line reaches the edge of
// the bar the robot brakes, pivots in place until the centre sensors
// re-acquire, then resumes PID.
//
// HAIR_ERR is how far out the line must be to call it a hairpin. sensorPos
// runs to +/-90, so 66 means "out on the outer three sensors". Raise it if
// normal corners are pivoting, lower it if hairpins are still being missed.
volatile bool hairEnabled = true;
const float HAIR_ERR = 66.0f;
const uint16_t HAIR_CONFIRM_MS = 12;     // must persist this long (noise)
const uint8_t HAIR_MAX_ON = 8;           // more lit = junction, not a fold
const uint16_t HAIR_BRAKE_MS = 60;       // reverse-brake burst before pivot
const uint8_t HAIR_BRAKE_PCT = 45;       // % reverse during that burst
const uint8_t HAIR_PIVOT_PCT = 80;       // % used for the in-place pivot
const uint16_t HAIR_PIVOT_MIN_MS = 90;   // pivot this long before looking
const uint16_t HAIR_PIVOT_MAX_MS = 1400; // give up, hand back to recovery
const uint16_t HAIR_SETTLE_MS = 40;      // straight nudge after pivot lands

// Lit sensors this far apart still count as one line, so a single dead or
// marginal channel cannot split one line into two clusters.
const int CLUSTER_GAP = 1;

// ================= PLAN ====================
enum : uint8_t {
  A_STRAIGHT = 0,
  A_LEFT,
  A_RIGHT,
  A_UTURN,
  A_STOP,
  A_FAN_ON,
  A_FAN_OFF,
  A_PICK,
  A_PLACE
};

struct PlanStep {
  uint8_t junctions; // act after this many junctions
  uint8_t action;
  uint8_t speed; // % follow speed for this step
  uint8_t pid;   // profile 0..4
  uint8_t color; // 0 = black line, 1 = white line
};

#define MAX_STEPS 12
PlanStep plan[MAX_STEPS];
uint8_t planCount = 0;

// ================= CORE 0 <-> CORE 1 =======
// Core 0 runs the control loop, core 1 runs the UI. Commands travel core1 ->
// core0 through the RP2040 hardware FIFO. Telemetry travels back as plain
// volatile scalars: every one is a naturally-aligned 32-bit-or-smaller store,
// so a Cortex-M0+ can't tear them, and a display that is one frame stale is
// harmless.
enum : uint32_t {
  CMD_IDLE = 1,     // stop everything, keep sensors polling
  CMD_RUN,          // start line following
  CMD_CALIBRATE,    // run the 7 s sweep
  CMD_ANALOG,       // poll all 16 MUX channels for the diagnostic screen
  CMD_MOTOR_TEST,   // drive motors from testL/testR
  CMD_APPLY_DIR     // re-read motorLdir/motorRdir into the drivers
};

enum Core0State : uint8_t { C0_IDLE = 0, C0_RUN, C0_CALIB, C0_ANALOG, C0_TEST };
volatile uint8_t core0State = C0_IDLE;

// Telemetry: core 0 writes, core 1 reads.
volatile uint16_t tmMask = 0;      // sensor bitmask
volatile float tmError = 0;        // PID error / line position
volatile uint8_t tmStep = 0;       // current plan step
volatile uint8_t tmJunctions = 0;  // junctions counted this step
volatile uint8_t tmCalibPct = 0;   // calibration progress 0..100
volatile bool tmRunning = false;   // core 0 is actually following a line
volatile uint8_t tmSpeed = 0;      // speed % in use right now (incl. burst)
volatile bool tmBurst = false;     // currently in a boost burst
volatile uint16_t tmLoopHz = 0;    // measured control-loop rate
volatile uint16_t tmHairpins = 0;  // switchbacks taken this run

// Core 0 only: when the hairpin pattern first appeared (for confirmation).
unsigned long hairSinceMs = 0;

// Motor-test requests: core 1 writes, core 0 acts.
volatile bool testL = false, testR = false;
const uint8_t testSpeed = 50; // % speed used while testing a motor

// ================= RUNTIME =================
#define NUM_SENSORS 16
int sensorBits[NUM_SENSORS];
uint16_t sensorMask = 0;
float error = 0, lastError = 0, integral = 0;
const float I_MAX = 200;

// ---- Per-sensor calibration ----
int sensorMin[NUM_SENSORS]; // ADC when sensor is OFF the line (background)
int sensorMax[NUM_SENSORS]; // ADC when sensor is ON the line
int sensorThr[NUM_SENSORS]; // per-sensor threshold = (min+max)/2
volatile bool calibrated = false;

// Weights reflecting C-shaped geometry: outer sensors curve inward, so their
// effective lateral position is less extreme than a straight bar.
const float sensorPos[NUM_SENSORS] = {-90, -78, -66, -54, -42, -30, -18, -6,
                                      6,   18,  30,  42,  54,  66,  78,  90};

uint8_t currentStep = 0;
uint8_t junctionsSeen = 0;
bool onJunction = false;
unsigned long lastJunctionTime = 0;
const unsigned long JUNCTION_COOLDOWN = 400; // ms between junction triggers
unsigned long lineLostTime = 0;

volatile bool fanOn = false;
// Written by core 0, read by core 1's Analog screen. Individual words never
// tear; a mixed-age row is fine for a diagnostic view.
volatile int analogRaw[16] = {0}; // raw 12-bit ADC for all 16 MUX channels

// ================= LOW LEVEL ===============
// The scan is the hard limit on loop rate, so it bypasses the Arduino layer:
// the four select lines are driven in ONE masked SIO write instead of four
// digitalWrite calls, and the ADC FIFO is read directly.
//
// MUX select lines are GPIO10..13 = a contiguous nibble, so the channel
// number maps straight onto the register with a single shift.
#define MUX_SHIFT 10
#define MUX_MASK (0xFu << MUX_SHIFT)

// Settling budget after switching the MUX. The 74HC4067 switches in well
// under 1 us; what actually needs time is the RC formed by the MUX on-
// resistance (~70 ohm) and the ADC's 12 pF sample cap, plus whatever cable
// capacitance the sensor board adds. 4 us is ~10 time constants for a
// typical build and measures identically to 10 us on the bench.
#define MUX_SETTLE_US 4

static inline void selectChannel(int ch) {
  // Single atomic write to all four select lines at once.
  gpio_put_masked(MUX_MASK, ((uint32_t)ch) << MUX_SHIFT);
}

// One conversion, straight from the ADC. ~2 us at the default 48 MHz ADC
// clock. Averaging is unnecessary here because the per-sensor threshold
// from calibration has far more margin than the ADC's noise floor.
static inline uint16_t adcRead() { return adc_read(); }

// Median of 3 - only used by calibration and the analog diagnostic screen,
// never in the control loop.
static uint16_t adcReadMedian3() {
  uint16_t a = adc_read(), b = adc_read(), c = adc_read();
  return max(min(a, b), min(max(a, b), c));
}

int pct2pwm(uint8_t p) { return (int)p * 255 / 100; }

void motorStop() {
  motorL.drive(0);
  motorR.drive(0);
}

// Hot path. The MUX is switched the instant the conversion for channel i
// completes, so the threshold comparison for i happens while i+1 is already
// settling instead of after it.
void readSensors(bool dark) {
  uint16_t mask = 0;
  selectChannel(0);
  delayMicroseconds(MUX_SETTLE_US);

  for (int i = 0; i < NUM_SENSORS; i++) {
    uint16_t adc = adcRead(); // sample+convert channel i
    if (i + 1 < NUM_SENSORS)
      selectChannel(i + 1);   // channel i+1 starts settling now
    int thr = calibrated ? sensorThr[i] : threshold;
    bool on = dark ? (adc > thr) : (adc < thr);
    sensorBits[i] = on;
    if (on)
      mask |= (1u << i);
    if (i + 1 < NUM_SENSORS)
      delayMicroseconds(MUX_SETTLE_US);
  }
  sensorMask = mask;
  tmMask = mask;
}

void readSensorsRaw(int *out) {
  for (int i = 0; i < NUM_SENSORS; i++) {
    selectChannel(i);
    delayMicroseconds(MUX_SETTLE_US);
    out[i] = adcReadMedian3();
  }
}

// All 16 MUX channels, not just the ones the follower uses, so the Analog
// screen shows whatever is wired to the sensor board.
void readAllChannels() {
  for (int i = 0; i < 16; i++) {
    selectChannel(i);
    delayMicroseconds(MUX_SETTLE_US);
    analogRaw[i] = adcReadMedian3();
  }
}

// ----------- CALIBRATION: timed sweep -----------
// Runs on core 0. Sweep the robot across the line by hand for ~7 s; core 1
// draws the progress bar from tmCalibPct, so the UI stays responsive.
void calibrateSensors() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }
  tmCalibPct = 0;
  Serial.println("CALIBRATION: sweep robot over line for 7 seconds...");

  unsigned long startMs = millis();
  const unsigned long CALIB_TIME = 7000;
  int raw[NUM_SENSORS];

  while (millis() - startMs < CALIB_TIME) {
    readSensorsRaw(raw);
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (raw[i] < sensorMin[i])
        sensorMin[i] = raw[i];
      if (raw[i] > sensorMax[i])
        sensorMax[i] = raw[i];
    }
    tmCalibPct = (millis() - startMs) * 100 / CALIB_TIME;
  }
  tmCalibPct = 100;

  // Per-sensor threshold = midpoint of that sensor's min/max. A sensor is
  // trusted only if it saw a clear swing during the sweep; the rest inherit
  // the average of the good ones so they don't false-trigger on noise.
  const int MIN_RANGE = 150;
  bool good[NUM_SENSORS];
  int goodCount = 0;
  long sumGoodThr = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    good[i] = ((sensorMax[i] - sensorMin[i]) >= MIN_RANGE);
    if (good[i]) {
      sensorThr[i] = (sensorMin[i] + sensorMax[i]) / 2;
      sumGoodThr += sensorThr[i];
      goodCount++;
    }
  }
  int fallbackThr = goodCount ? (int)(sumGoodThr / goodCount) : 2048;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!good[i])
      sensorThr[i] = fallbackThr;
    Serial.printf("  S%02d: min=%4d max=%4d thr=%4d %s\n", i, sensorMin[i],
                  sensorMax[i], sensorThr[i], good[i] ? "OK" : "weak");
  }

  threshold = fallbackThr;
  calibrated = (goodCount >= 3);
  Serial.printf("CALIBRATION DONE: avgThreshold=%d goodSensors=%d cal=%d\n",
                threshold, goodCount, calibrated);
}

// A plain centroid over every lit sensor fails at a switchback. Both legs of
// the fold sit under the bar at once, so averaging them lands the error
// between the two - the robot reads "centred" and drives straight off the
// track. Grouping the lit sensors into clusters and following only the one
// nearest to where the line was last tick keeps the robot on its own leg.
#define MAX_CLUSTERS 8
float clusterPos[MAX_CLUSTERS];
int clusterSize[MAX_CLUSTERS];
int clusterCount = 0;

// Where the followed line sat last tick, so we can tell the two legs apart.
float trackPos = 0;
bool trackValid = false;

void findClusters() {
  clusterCount = 0;
  int i = 0;
  while (i < NUM_SENSORS) {
    if (!sensorBits[i]) {
      i++;
      continue;
    }
    float sum = 0;
    int cnt = 0;
    int j = i;
    int lastOn = i;
    // Walk forward while the gaps stay small enough to be one line.
    while (j < NUM_SENSORS) {
      if (sensorBits[j]) {
        sum += sensorPos[j];
        cnt++;
        lastOn = j;
      } else if (j - lastOn > CLUSTER_GAP) {
        break;
      }
      j++;
    }
    if (clusterCount < MAX_CLUSTERS) {
      clusterPos[clusterCount] = sum / cnt;
      clusterSize[clusterCount] = cnt;
      clusterCount++;
    }
    i = lastOn + 1;
  }
}

float getLineError() {
  findClusters();

  if (clusterCount == 0) {
    trackValid = false;
    return lastError; // hold last known direction
  }
  if (clusterCount == 1) {
    trackPos = clusterPos[0];
    trackValid = true;
    return trackPos;
  }

  // More than one line under the bar. Without history take the widest group,
  // otherwise stay with whichever sits closest to the line we were following.
  int best = 0;
  if (!trackValid) {
    for (int c = 1; c < clusterCount; c++)
      if (clusterSize[c] > clusterSize[best])
        best = c;
  } else {
    float bestD = fabsf(clusterPos[0] - trackPos);
    for (int c = 1; c < clusterCount; c++) {
      float d = fabsf(clusterPos[c] - trackPos);
      if (d < bestD) {
        bestD = d;
        best = c;
      }
    }
  }

  trackPos = clusterPos[best];
  trackValid = true;
  return trackPos;
}

int sensorsOn() {
  int n = 0;
  for (int i = 0; i < NUM_SENSORS; i++)
    if (sensorBits[i])
      n++;
  return n;
}

// C-shaped array: outer sensors curve inward/forward. Requiring a centre
// sensor as well stops a hard curve from registering as a junction.
bool centerOnLine() { return sensorBits[7] || sensorBits[8]; }
bool lineLost() { return sensorMask == 0; }
bool nodeLeft() {
  return sensorBits[0] && sensorBits[1] && sensorBits[2] && sensorBits[3] &&
         centerOnLine();
}
bool nodeRight() {
  return sensorBits[12] && sensorBits[13] && sensorBits[14] &&
         sensorBits[15] && centerOnLine();
}

// ================= MOTION ==================
// Burst state machine. Lives on core 0 next to the PID because it needs the
// per-iteration error, not a sampled copy.
enum BurstPhase : uint8_t { B_OFF = 0, B_CRUISE, B_BURST };
static uint8_t burstPhase = B_OFF;
static unsigned long burstT0 = 0;     // start of the current phase
static unsigned long stableSince = 0; // when the line last became stable
static float bandLo = 0, bandHi = 0;  // error range seen during the calm spell

void resetBurst() {
  burstPhase = B_OFF;
  burstT0 = 0;
  stableSince = 0;
}

// Returns the speed % to use this iteration: either the set speed or the
// boosted speed, based on how steady the line has been.
//
// Stability is measured as the peak-to-peak spread of the error over the
// recent past, NOT as a per-iteration derivative. A derivative shrinks as
// the loop gets faster, so it would silently change meaning; peak-to-peak
// over a time window means the same thing at any loop rate.
//
// The gate is deliberately asymmetric: becoming eligible takes
// STABLE_HOLD_MS of continuous calm, losing it is instant. A corner kills
// the boost on the first iteration that sees the error move, which is what
// keeps the robot on the line when the motors are geared for 600 rpm.
static uint8_t burstSpeed(uint8_t setPct, float err) {
  if (burstBoost == 0)
    return setPct;

  unsigned long now = millis();

  // Off-centre at all -> definitely not a straight.
  if (fabsf(err) > STABLE_ERR_ABS) {
    resetBurst();
    return setPct;
  }

  // The line reaching the outer sensors means something is coming even if the
  // centroid still looks calm. Never boost into that.
  for (int i = 0; i < BURST_EDGE_GUARD; i++) {
    if (sensorBits[i] || sensorBits[NUM_SENSORS - 1 - i]) {
      resetBurst();
      return setPct;
    }
  }

  if (stableSince == 0) { // start a fresh calm spell
    stableSince = now;
    bandLo = bandHi = err;
    return setPct;
  }

  if (err < bandLo)
    bandLo = err;
  if (err > bandHi)
    bandHi = err;

  if (bandHi - bandLo > STABLE_BAND) { // the line moved: not a straight
    resetBurst();
    return setPct;
  }

  if (now - stableSince < STABLE_HOLD_MS)
    return setPct; // calm, but not for long enough yet

  switch (burstPhase) {
  case B_BURST:
    if (now - burstT0 >= BURST_MS) { // burst done -> settle at set speed
      burstPhase = B_CRUISE;
      burstT0 = now;
      return setPct;
    }
    break;
  case B_CRUISE:
    if (now - burstT0 >= CRUISE_MS) { // cruise done -> burst again
      burstPhase = B_BURST;
      burstT0 = now;
    } else {
      return setPct;
    }
    break;
  default: // first burst of this straight
    burstPhase = B_BURST;
    burstT0 = now;
    break;
  }

  int boosted = (int)setPct + (int)burstBoost;
  return (uint8_t)min(boosted, 100);
}

void followPid(uint8_t spdPct, uint8_t pidIdx) {
  error = getLineError();
  float dErr = error - lastError;

  integral = constrain(integral + error, -I_MAX, I_MAX);
  PidProfile &p = pidProf[pidIdx];
  float out = p.kp * error + p.ki * integral + p.kd * dErr;
  lastError = error;

  uint8_t usePct = burstSpeed(spdPct, error);
  int base = pct2pwm(usePct);

  int l = base + (int)out;
  int r = base - (int)out;

  // Headroom preservation. At high base speed the outer wheel saturates at
  // 255 long before the inner one bottoms out, so the differential the PID
  // actually asked for silently gets clipped - exactly when the correction
  // matters most. Shifting both wheels down keeps the full differential.
  int over = max(l, r) - 255;
  if (over > 0) {
    l -= over;
    r -= over;
  }

  motorL.drive(constrain(l, -255, 255));
  motorR.drive(constrain(r, -255, 255));

  tmError = error;
  tmSpeed = usePct;
  tmBurst = (burstPhase == B_BURST);
}

// dir: +1 = rotate right, -1 = rotate left. Stops when the centre sensors
// re-acquire the line.
bool rotateUntilLine(int dir, bool dark, unsigned long timeoutMs) {
  int s = pct2pwm(rotSpeed);
  motorL.drive(dir > 0 ? s : -s);
  motorR.drive(dir > 0 ? -s : s);
  unsigned long t0 = millis();
  delay(120); // rotate off the current line first
  while (millis() - t0 < timeoutMs) {
    readSensors(dark);
    if (centerOnLine()) {
      motorStop();
      return true;
    }
  }
  motorStop();
  return false;
}

void nudgeForward(int ms) {
  int s = pct2pwm(baseSpeed) * 2 / 3;
  motorL.drive(s);
  motorR.drive(s);
  delay(ms);
  motorStop();
}

// ================= ACTIONS =================
void executeAction(PlanStep &st, bool dark) {
  switch (st.action) {
  case A_STRAIGHT:
    nudgeForward(140);
    break;
  case A_LEFT:
    nudgeForward(90);
    rotateUntilLine(-1, dark, 2500);
    break;
  case A_RIGHT:
    nudgeForward(90);
    rotateUntilLine(+1, dark, 2500);
    break;
  case A_UTURN:
    rotateUntilLine(+1, dark, 3500);
    break;
  case A_STOP:
    motorStop();
    core0State = C0_IDLE;
    tmRunning = false;
    break;
  case A_FAN_ON:
    fanOn = true;
    digitalWrite(FAN_PIN, HIGH);
    break;
  case A_FAN_OFF:
    fanOn = false;
    digitalWrite(FAN_PIN, LOW);
    break;
  case A_PICK:
    motorStop();
    arm.write(35);
    delay(450);
    break;
  case A_PLACE:
    motorStop();
    arm.write(120);
    delay(450);
    break;
  }
  integral = 0;
  lastError = 0;
  resetBurst(); // the straight is over; earn the next burst from scratch
}

// ================= RUN LOGIC ===============
void startRun() {
  currentStep = 0;
  junctionsSeen = 0;
  onJunction = false;
  integral = 0;
  lastError = 0;
  lastJunctionTime = 0;
  lineLostTime = 0;
  resetBurst();
  trackValid = false;
  hairSinceMs = 0;
  tmStep = 0;
  tmJunctions = 0;
  tmHairpins = 0;
  tmRunning = true;
  core0State = C0_RUN;
}

void stopAll() {
  core0State = C0_IDLE;
  tmRunning = false;
  motorStop();
}

// ---- Switchback handling ----
// The turn that threw the robot off is folded back past 90 degrees. No amount
// of PID gain fixes it: the robot physically cannot arc that tight while
// still moving forward, so it drives across the fold and picks up the far leg
// or nothing at all. The answer is to stop and rotate on the spot.
//
// isHairpin() decides. The line has to be right out at the edge of the bar and
// only a few sensors may be lit - a wide pattern is a junction or a crossing,
// and those must keep going straight, not pivot.
bool isHairpin(float err, int nOn) {
  if (!hairEnabled)
    return false;
  if (nOn == 0 || nOn > HAIR_MAX_ON)
    return false;
  if (fabsf(err) < HAIR_ERR)
    return false;
  // A real fold puts the line on one side only. Both outer groups lit means a
  // crossing, so leave it to the junction logic.
  bool leftEdge = sensorBits[0] || sensorBits[1] || sensorBits[2];
  bool rightEdge = sensorBits[NUM_SENSORS - 1] || sensorBits[NUM_SENSORS - 2] ||
                   sensorBits[NUM_SENSORS - 3];
  if (leftEdge && rightEdge)
    return false;
  return true;
}

// Brake hard, pivot in place toward the line, resume.
// dir: +1 = line is to the right (rotate right), -1 = rotate left.
void takeHairpin(int dir, bool dark) {
  tmHairpins++;

  // 1. Kill the forward momentum. A gentle ramp-down would coast us clean
  //    past the fold.
  int b = pct2pwm(HAIR_BRAKE_PCT);
  motorL.drive(-b);
  motorR.drive(-b);
  delay(HAIR_BRAKE_MS);
  motorStop();

  // 2. Pivot in place. Counter-rotating the wheels turns the robot about its
  //    own centre, so the sensor bar sweeps across the fold instead of driving
  //    away from it.
  int s = pct2pwm(HAIR_PIVOT_PCT);
  motorL.drive(dir > 0 ? s : -s);
  motorR.drive(dir > 0 ? -s : s);

  unsigned long t0 = millis();
  while (millis() - t0 < HAIR_PIVOT_MAX_MS) {
    readSensors(dark);
    // Ignore the first stretch: we start ON the line we came in on, so looking
    // immediately would "find" it at once and pivot nowhere.
    if (millis() - t0 >= HAIR_PIVOT_MIN_MS && centerOnLine() &&
        sensorsOn() <= HAIR_MAX_ON)
      break;
  }
  motorStop();

  // 3. Straighten up briefly so the PID restarts pointing down the new leg
  //    rather than still swinging.
  int f = pct2pwm(baseSpeed) / 2;
  motorL.drive(f);
  motorR.drive(f);
  delay(HAIR_SETTLE_MS);
  motorStop();

  // The old PID history describes a different line now.
  integral = 0;
  lastError = 0;
  trackValid = false;
  resetBurst();
}

void runTick() {
  bool usePlan = (planCount > 0) && (currentStep < planCount);
  PlanStep st;
  if (usePlan)
    st = plan[currentStep];
  else {
    st.junctions = 255;
    st.action = A_STRAIGHT;
    st.speed = baseSpeed;
    st.pid = activePid;
    st.color = lineIsDark ? 0 : 1;
  }

  bool dark = (st.color == 0);
  readSensors(dark);

  // ---- junction counting (cooldown prevents double-triggers) ----
  bool junc = nodeLeft() || nodeRight();
  if (junc && !onJunction &&
      (millis() - lastJunctionTime > JUNCTION_COOLDOWN)) {
    onJunction = true;
    lastJunctionTime = millis();
    junctionsSeen++;
    tmJunctions = junctionsSeen;
    if (usePlan && junctionsSeen >= st.junctions) {
      executeAction(st, dark);
      junctionsSeen = 0;
      onJunction = false;
      currentStep++;
      tmStep = currentStep;
      tmJunctions = 0;
      return;
    }
  }
  if (!junc)
    onJunction = false;

  // ---- lost-line recovery: spin toward the last known side ----
  if (lineLost()) {
    resetBurst();
    trackValid = false;
    if (lineLostTime == 0)
      lineLostTime = millis();
    if (millis() - lineLostTime > 2000) { // give up after 2 s
      stopAll();
      lineLostTime = 0;
      return;
    }
    int s = pct2pwm(rotSpeed) / 2; // half speed so we don't overshoot
    if (lastError >= 0) {
      motorL.drive(s);
      motorR.drive(-s);
    } else {
      motorL.drive(-s);
      motorR.drive(s);
    }
    return;
  }
  lineLostTime = 0;

  // ---- switchback ----
  // Confirmed over a few consecutive ticks so a single noisy scan at the edge
  // of the bar cannot trigger a pivot mid-straight.
  float err = getLineError();
  if (isHairpin(err, sensorsOn())) {
    if (hairSinceMs == 0)
      hairSinceMs = millis();
    if (millis() - hairSinceMs >= HAIR_CONFIRM_MS) {
      hairSinceMs = 0;
      takeHairpin(err > 0 ? +1 : -1, dark);
      return;
    }
  } else {
    hairSinceMs = 0;
  }

  followPid(st.speed, st.pid);
}

// ==========================================================================
//  CORE 1 - user interface
//  Everything below runs on the second core: button edge detection, menu
//  state and OLED rendering. It never touches the motors directly; it posts
//  a CMD_* through the FIFO and lets core 0 act on it.
// ==========================================================================

unsigned long lastOled = 0;
unsigned long lastDebounce = 0;
int lastUpState = HIGH, lastDownState = HIGH, lastSelState = HIGH,
    lastBackState = HIGH;
bool displayOff = false; // panel powered down for the duration of a run

enum UiState : uint8_t {
  S_MENU = 0,
  S_PID,
  S_SPEED,
  S_SENSORS,
  S_ANALOG,
  S_MOTOR,
  S_SETTINGS,
  S_CALIB,
  S_LASTRUN // post-run summary
};
uint8_t uiState = S_MENU;

const char *MENU_ITEMS[] = {"Start",    "Calibrate", "PID",    "Speed",
                            "Line",     "Sensors",   "Analog", "Motors",
                            "Settings", "Save"};
const int MENU_N = 10;
int menuSel = 0;
int menuTop = 0; // first visible row (scroll offset)

int pidField = 0;
bool pidEditing = false; // 0=profile 1=Kp 2=Ki 3=Kd
int spdField = 0;
bool spdEditing = false; // 0=follow 1=rotate 2=burst boost
const int SPD_FIELDS = 4;
int motorField = 0;      // 0=Left run 1=Right run 2=L pol 3=R pol
bool setEditing = false; // editing the B/W threshold

unsigned long menuFlash = 0; // "SAVED" toast timer
const int debounceDelay = 40;

void saveConfig();
void updateOled();

// Post a command to core 0. push_nb never blocks: if the FIFO is full core 0
// is mid-action and the next press will get through instead.
void sendCmd(uint32_t c) { rp2040.fifo.push_nb(c); }

// ================= MENU ACTIONS ============
void doMenuSelect() {
  switch (menuSel) {
  case 0:
    sendCmd(CMD_RUN);
    break; // Start -> line follow
  case 1:
    uiState = S_CALIB;
    sendCmd(CMD_CALIBRATE);
    break; // Calibrate (core 0 sweeps, core 1 shows progress)
  case 2:
    uiState = S_PID;
    pidField = 0;
    pidEditing = false;
    break;
  case 3:
    uiState = S_SPEED;
    spdField = 0;
    spdEditing = false;
    break;
  case 4:
    lineIsDark = !lineIsDark;
    saveConfig();
    menuFlash = millis();
    break; // Line colour
  case 5:
    uiState = S_SENSORS;
    break;
  case 6:
    uiState = S_ANALOG;
    sendCmd(CMD_ANALOG);
    break;
  case 7:
    motorField = 0;
    testL = testR = false;
    uiState = S_MOTOR;
    sendCmd(CMD_MOTOR_TEST);
    break;
  case 8:
    setEditing = false;
    uiState = S_SETTINGS;
    break;
  case 9:
    saveConfig();
    menuFlash = millis();
    break; // Save to flash
  }
}

// ---- UP / DOWN / SELECT / BACK dispatch by UI state ----
void uiUp() {
  if (tmRunning)
    return;
  switch (uiState) {
  case S_MENU:
    menuSel = (menuSel + MENU_N - 1) % MENU_N;
    break;
  case S_PID:
    if (!pidEditing)
      pidField = (pidField + 3) % 4;
    else
      switch (pidField) {
      case 0:
        activePid = (activePid + 1) % 5;
        break;
      case 1:
        pidProf[activePid].kp += 0.1f;
        break;
      case 2:
        pidProf[activePid].ki += 0.001f;
        break;
      case 3:
        pidProf[activePid].kd += 1.0f;
        break;
      }
    break;
  case S_SPEED:
    if (!spdEditing)
      spdField = (spdField + SPD_FIELDS - 1) % SPD_FIELDS;
    else if (spdField == 0)
      baseSpeed = (baseSpeed >= 95) ? 100 : baseSpeed + 5;
    else if (spdField == 1)
      rotSpeed = (rotSpeed >= 95) ? 100 : rotSpeed + 5;
    else if (spdField == 2)
      burstBoost = (burstBoost >= 45) ? 50 : burstBoost + 5;
    else
      hairEnabled = !hairEnabled;
    break;
  case S_MOTOR:
    motorField = (motorField + 3) % 4;
    break;
  case S_SETTINGS:
    if (setEditing)
      threshold = (threshold >= 4070) ? 4095 : threshold + 25;
    break;
  default:
    break;
  }
}

void uiDown() {
  if (tmRunning)
    return;
  switch (uiState) {
  case S_MENU:
    menuSel = (menuSel + 1) % MENU_N;
    break;
  case S_PID:
    if (!pidEditing)
      pidField = (pidField + 1) % 4;
    else
      switch (pidField) {
      case 0:
        activePid = (activePid + 4) % 5;
        break;
      case 1:
        pidProf[activePid].kp = max(0.0f, pidProf[activePid].kp - 0.1f);
        break;
      case 2:
        pidProf[activePid].ki = max(0.0f, pidProf[activePid].ki - 0.001f);
        break;
      case 3:
        pidProf[activePid].kd = max(0.0f, pidProf[activePid].kd - 1.0f);
        break;
      }
    break;
  case S_SPEED:
    if (!spdEditing)
      spdField = (spdField + 1) % SPD_FIELDS;
    else if (spdField == 0)
      baseSpeed = (baseSpeed <= 5) ? 0 : baseSpeed - 5;
    else if (spdField == 1)
      rotSpeed = (rotSpeed <= 5) ? 0 : rotSpeed - 5;
    else if (spdField == 2)
      burstBoost = (burstBoost <= 5) ? 0 : burstBoost - 5;
    else
      hairEnabled = !hairEnabled;
    break;
  case S_MOTOR:
    motorField = (motorField + 1) % 4;
    break;
  case S_SETTINGS:
    if (setEditing)
      threshold = (threshold <= 25) ? 0 : threshold - 25;
    break;
  default:
    break;
  }
}

void uiSelect() {
  if (tmRunning)
    return;
  switch (uiState) {
  case S_MENU:
    doMenuSelect();
    break;
  case S_PID:
    pidEditing = !pidEditing;
    break;
  case S_SPEED:
    spdEditing = !spdEditing;
    break;
  case S_SETTINGS:
    setEditing = !setEditing;
    break;
  case S_MOTOR:
    switch (motorField) {
    case 0:
      testL = !testL;
      break;
    case 1:
      testR = !testR;
      break;
    case 2:
      motorLdir = -motorLdir;
      sendCmd(CMD_APPLY_DIR);
      break; // flip left polarity, core 0 applies it
    case 3:
      motorRdir = -motorRdir;
      sendCmd(CMD_APPLY_DIR);
      break;
    }
    break;
  default:
    break;
  }
}

void uiBack() {
  if (tmRunning) { // BTN4 = STOP during a run
    sendCmd(CMD_IDLE);
    uiState = S_MENU;
    return;
  }
  switch (uiState) {
  case S_PID:
    if (pidEditing)
      pidEditing = false;
    else {
      saveConfig();
      uiState = S_MENU;
    }
    break;
  case S_SPEED:
    if (spdEditing)
      spdEditing = false;
    else {
      saveConfig();
      uiState = S_MENU;
    }
    break;
  case S_SENSORS:
    uiState = S_MENU;
    break;
  case S_ANALOG:
    uiState = S_MENU;
    sendCmd(CMD_IDLE);
    break;
  case S_CALIB:
    uiState = S_MENU;
    break; // core 0 finishes the sweep on its own
  case S_SETTINGS:
    if (setEditing)
      setEditing = false;
    else {
      saveConfig();
      uiState = S_MENU;
    }
    break;
  case S_MOTOR:
    testL = testR = false;
    sendCmd(CMD_IDLE);
    saveConfig(); // persist any polarity changes
    uiState = S_MENU;
    break;
  default:
    break;
  }
}

// ================= BUTTONS =================
void updateButtons() {
  if (millis() - lastDebounce < debounceDelay)
    return;
  int u = digitalRead(BTN_START);
  int d = digitalRead(BTN_MENU);
  int s = digitalRead(BTN_SET);
  int b = digitalRead(BTN_STOP);
  bool acted = false;

  // Post-run summary: any key dismisses it, without falling through to the
  // normal per-state handlers.
  if (uiState == S_LASTRUN) {
    if ((u == LOW && lastUpState == HIGH) || (d == LOW && lastDownState == HIGH) ||
        (s == LOW && lastSelState == HIGH) || (b == LOW && lastBackState == HIGH)) {
      uiState = S_MENU;
      lastDebounce = millis();
    }
    lastUpState = u;
    lastDownState = d;
    lastSelState = s;
    lastBackState = b;
    return;
  }

  if (u == LOW && lastUpState == HIGH) {
    uiUp();
    acted = true;
  }
  if (d == LOW && lastDownState == HIGH) {
    uiDown();
    acted = true;
  }
  if (s == LOW && lastSelState == HIGH) {
    uiSelect();
    acted = true;
  }
  if (b == LOW && lastBackState == HIGH) {
    uiBack();
    acted = true;
  }
  lastUpState = u;
  lastDownState = d;
  lastSelState = s;
  lastBackState = b;
  if (acted) {
    lastDebounce = millis();
    updateOled();
  }
}

// ================= OLED UI (128x64) ========
// Every screen shares a rounded title bar and a bottom hint bar; the current
// row gets a rounded highlight; the main menu shows live values inline and
// scrolls in a 4-row window.

static int uiTextW(const char *s) { return (int)strlen(s) * 6; } // 6px/char

void drawHeader(const char *title, const char *info) {
  oled.fillRoundRect(0, 0, 128, 13, 3, SSD1306_WHITE);
  oled.setTextColor(SSD1306_BLACK);
  oled.setCursor(5, 3);
  oled.print(title);
  if (info && info[0]) {
    oled.setCursor(123 - uiTextW(info), 3);
    oled.print(info);
  }
  oled.setTextColor(SSD1306_WHITE);
}

void drawFooter(const char *hint) {
  oled.drawFastHLine(0, 53, 128, SSD1306_WHITE);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(3, 56);
  oled.print(hint);
}

void drawScrollbar(int top, int visible, int total) {
  if (total <= visible)
    return;
  const int x = 125, y0 = 15, h = 46;
  oled.drawFastVLine(x + 1, y0, h, SSD1306_WHITE);
  int th = max(6, h * visible / total);
  int ty = y0 + (h - th) * top / (total - visible);
  oled.fillRoundRect(x, ty, 3, th, 1, SSD1306_WHITE);
}

// Shown once, after a run ends, on the screen that comes back up. Nothing is
// drawn during the run itself - the panel is off - so this is where the last
// telemetry from core 0 finally gets displayed.
void drawLastRunScreen() {
  drawHeader("LAST RUN", "");
  oled.setTextColor(SSD1306_WHITE);

  oled.setCursor(4, 17);
  oled.print("Loop  ");
  oled.print(tmLoopHz);
  oled.print(" Hz");

  oled.setCursor(4, 27);
  oled.print("Step  ");
  oled.print(tmStep + 1);
  oled.print("   Junc ");
  oled.print(tmJunctions);

  oled.setCursor(4, 37);
  oled.print("Speed ");
  oled.print(tmSpeed);
  oled.print("%  ");
  oled.print(burstBoost ? "BURST" : "no brst");

  oled.setCursor(4, 47);
  oled.print("Hairpins ");
  oled.print(tmHairpins);

  drawFooter("any key = menu");
}

void drawMenuScreen() {
  char info[8];
  snprintf(info, sizeof(info), "P%d", activePid + 1);
  drawHeader("MENU", info);

  const int VISIBLE = 4;
  if (menuSel < menuTop)
    menuTop = menuSel;
  if (menuSel >= menuTop + VISIBLE)
    menuTop = menuSel - VISIBLE + 1;

  char valBuf[10];
  for (int r = 0; r < VISIBLE; r++) {
    int i = menuTop + r;
    if (i >= MENU_N)
      break;
    int y = 15 + r * 12;
    bool sel = (i == menuSel);
    if (sel) {
      oled.fillRoundRect(0, y - 1, 122, 12, 2, SSD1306_WHITE);
      oled.setTextColor(SSD1306_BLACK);
    } else {
      oled.setTextColor(SSD1306_WHITE);
    }
    oled.setCursor(5, y + 1);
    oled.print(MENU_ITEMS[i]);

    valBuf[0] = 0;
    switch (i) {
    case 1:
      strcpy(valBuf, calibrated ? "OK" : "--");
      break;
    case 2:
      snprintf(valBuf, sizeof(valBuf), "P%d", activePid + 1);
      break;
    case 3:
      snprintf(valBuf, sizeof(valBuf), "%d%%", baseSpeed);
      break;
    case 4:
      strcpy(valBuf, lineIsDark ? "BLK" : "WHT");
      break;
    case 7:
      snprintf(valBuf, sizeof(valBuf), "%c/%c", motorLdir > 0 ? 'N' : 'R',
               motorRdir > 0 ? 'N' : 'R');
      break;
    case 8:
      snprintf(valBuf, sizeof(valBuf), "%d", threshold);
      break;
    }
    if (valBuf[0]) {
      oled.setCursor(118 - uiTextW(valBuf), y + 1);
      oled.print(valBuf);
    }
    oled.setTextColor(SSD1306_WHITE);
  }
  drawScrollbar(menuTop, VISIBLE, MENU_N);

  if (millis() - menuFlash < 1000) {
    oled.fillRoundRect(34, 2, 60, 11, 2, SSD1306_BLACK);
    oled.drawRoundRect(34, 2, 60, 11, 2, SSD1306_WHITE);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(48, 4);
    oled.print("SAVED");
  }
}

void drawPidScreen() {
  char info[8];
  snprintf(info, sizeof(info), "P%d", activePid + 1);
  drawHeader("PID EDIT", info);

  const char *lbl[4] = {"Profile", "Kp", "Ki", "Kd"};
  char val[4][12];
  snprintf(val[0], 12, "PID %d", activePid + 1);
  dtostrf(pidProf[activePid].kp, 0, 2, val[1]);
  dtostrf(pidProf[activePid].ki, 0, 4, val[2]);
  dtostrf(pidProf[activePid].kd, 0, 1, val[3]);

  for (int i = 0; i < 4; i++) {
    int y = 15 + i * 9;
    if (i == pidField) {
      if (pidEditing) {
        oled.fillRoundRect(0, y - 1, 128, 10, 2, SSD1306_WHITE);
        oled.setTextColor(SSD1306_BLACK);
      } else {
        oled.drawRoundRect(0, y - 1, 128, 10, 2, SSD1306_WHITE);
        oled.setTextColor(SSD1306_WHITE);
      }
    } else {
      oled.setTextColor(SSD1306_WHITE);
    }
    oled.setCursor(4, y);
    oled.print(lbl[i]);
    oled.setCursor(122 - uiTextW(val[i]), y);
    oled.print(val[i]);
    oled.setTextColor(SSD1306_WHITE);
  }
  drawFooter(pidEditing ? "SEL ok  U/D +/-" : "SEL edit  BK back");
}

void drawSpeedScreen() {
  drawHeader("SPEED", "");
  const char *lbl[SPD_FIELDS] = {"Follow", "Rotate", "Burst", "Turn"};
  const int v[3] = {baseSpeed, rotSpeed, burstBoost};
  const int vmax[3] = {100, 100, 50}; // burst tops out at +50%
  // The three speeds get a bar each (15px rows); the hairpin toggle is a
  // compact 10px row, otherwise the fourth row falls off the panel.
  for (int i = 0; i < SPD_FIELDS; i++) {
    int y = (i < 3) ? (14 + i * 15) : 54;
    int rowH = (i < 3) ? 15 : 9;
    if (i == spdField) {
      if (spdEditing)
        oled.drawRoundRect(1, y - 3, 126, rowH + 2, 3, SSD1306_WHITE);
      else
        oled.fillRect(0, y - 2, 2, rowH, SSD1306_WHITE);
    }
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(5, y);
    oled.print(lbl[i]);

    char num[8];
    if (i == 3) {
      snprintf(num, sizeof(num), "%s", hairEnabled ? "ON" : "OFF");
      oled.setCursor(120 - uiTextW(num), y);
      oled.print(num);
      continue; // toggle has no bar
    }

    if (i == 2 && v[i] == 0)
      snprintf(num, sizeof(num), "%s", "OFF");
    else
      snprintf(num, sizeof(num), "%s%d%%", i == 2 ? "+" : "", v[i]);
    oled.setCursor(120 - uiTextW(num), y);
    oled.print(num);
    int by = y + 9;
    oled.drawRoundRect(4, by, 120, 5, 2, SSD1306_WHITE);
    int w = 118 * v[i] / vmax[i];
    if (w > 0)
      oled.fillRect(5, by + 1, max(2, w), 3, SSD1306_WHITE);
  }
  drawFooter(spdEditing ? "SEL ok  U/D +/-" : "SEL edit  BK back");
}

void drawSensorScreen() {
  uint16_t m = tmMask;
  drawHeader("SENSORS", m ? "LINE" : "--");
  for (int i = 0; i < NUM_SENSORS; i++) {
    int x = 1 + i * 8;
    if (m & (1 << i))
      oled.fillRoundRect(x, 16, 7, 26, 1, SSD1306_WHITE);
    else
      oled.drawRoundRect(x, 16, 7, 26, 1, SSD1306_WHITE);
  }
  oled.drawFastVLine(64, 15, 28, SSD1306_WHITE); // centre guide
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(4, 45);
  oled.print("err ");
  oled.print(tmError, 0);
  drawFooter("BTN4 = BACK");
}

// Raw 12-bit ADC for all 16 MUX channels as a 4x4 grid (ch = row*4 + col).
void drawAnalogScreen() {
  drawHeader("ANALOG", "ch0-15");
  oled.setTextColor(SSD1306_WHITE);
  for (int i = 0; i < 16; i++) {
    int cx = (i % 4) * 32;
    int y = 17 + (i / 4) * 9;
    char buf[6];
    snprintf(buf, sizeof(buf), "%4d", analogRaw[i]);
    oled.setCursor(cx + 30 - uiTextW(buf), y);
    oled.print(buf);
  }
  drawFooter("row-major  BK back");
}

void drawMotorScreen() {
  drawHeader("MOTOR TEST", "");
  const char *lbl[4] = {"Left  FWD", "Right FWD", "L Polarity", "R Polarity"};
  char val[4][8];
  strcpy(val[0], testL ? "RUN" : "off");
  strcpy(val[1], testR ? "RUN" : "off");
  strcpy(val[2], motorLdir > 0 ? "NORM" : "REV");
  strcpy(val[3], motorRdir > 0 ? "NORM" : "REV");

  for (int i = 0; i < 4; i++) {
    int y = 15 + i * 9;
    if (i == motorField) {
      oled.fillRoundRect(0, y - 1, 128, 10, 2, SSD1306_WHITE);
      oled.setTextColor(SSD1306_BLACK);
    } else {
      oled.setTextColor(SSD1306_WHITE);
    }
    oled.setCursor(4, y);
    oled.print(lbl[i]);
    oled.setCursor(122 - uiTextW(val[i]), y);
    oled.print(val[i]);
    oled.setTextColor(SSD1306_WHITE);
  }
  drawFooter("SEL toggle  BK back");
}

// Threshold = raw ADC cutoff separating a black line from a white one when
// no calibration is loaded (dark line = ADC above it, white line = below).
void drawSettingsScreen() {
  drawHeader("SETTINGS", "");
  int y = 24;
  if (setEditing) {
    oled.fillRoundRect(0, y - 3, 128, 13, 2, SSD1306_WHITE);
    oled.setTextColor(SSD1306_BLACK);
  } else {
    oled.drawRoundRect(0, y - 3, 128, 13, 2, SSD1306_WHITE);
    oled.setTextColor(SSD1306_WHITE);
  }
  oled.setCursor(5, y);
  oled.print("Threshold");
  char v[8];
  snprintf(v, sizeof(v), "%d", threshold);
  oled.setCursor(120 - uiTextW(v), y);
  oled.print(v);
  oled.setTextColor(SSD1306_WHITE);
  drawFooter(setEditing ? "U/D +/-  SEL ok" : "SEL edit  BK back");
}

// Live progress of the sweep running on core 0.
void drawCalibScreen() {
  drawHeader("CALIBRATE", lineIsDark ? "BLK" : "WHT");
  uint8_t pct = tmCalibPct;
  oled.setTextColor(SSD1306_WHITE);
  if (core0State == C0_CALIB) {
    oled.setCursor(6, 20);
    oled.print("Sweep robot across");
    oled.setCursor(6, 30);
    oled.print("the line...");
    oled.drawRoundRect(4, 42, 120, 9, 2, SSD1306_WHITE);
    if (pct > 0)
      oled.fillRoundRect(6, 44, max(1, (int)pct * 116 / 100), 5, 1,
                         SSD1306_WHITE);
    drawFooter("hold still-ish");
  } else {
    oled.setCursor(4, 20);
    oled.print(calibrated ? "Status: OK" : "Status: WEAK");
    oled.setCursor(4, 32);
    oled.print("Thr avg: ");
    oled.print(threshold);
    drawFooter("BTN4 = BACK");
  }
}

void updateOled() {
  if (!oledOk)
    return;
  // Never called while running - the panel is powered down for the whole
  // run, so there is no run screen to draw.
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  switch (uiState) {
  case S_PID:
    drawPidScreen();
    break;
  case S_SPEED:
    drawSpeedScreen();
    break;
  case S_SENSORS:
    drawSensorScreen();
    break;
  case S_ANALOG:
    drawAnalogScreen();
    break;
  case S_MOTOR:
    drawMotorScreen();
    break;
  case S_SETTINGS:
    drawSettingsScreen();
    break;
  case S_CALIB:
    drawCalibScreen();
    break;
  case S_LASTRUN:
    drawLastRunScreen();
    break;
  default:
    drawMenuScreen();
    break;
  }
  oled.display();
}

// ================= FLASH CONFIG ============
// RP2040 has no NVS, so the whole config goes into the emulated EEPROM
// (one 4 KB flash sector) as a single versioned struct.
// Bump the last byte whenever Config gains a field, so an older saved blob
// is rejected instead of being read back misaligned.
#define CFG_MAGIC 0x4C46524Cu // "LFRL"
#define EEPROM_SIZE 1024

struct Config {
  uint32_t magic;
  PidProfile pid[5];
  PlanStep plan[MAX_STEPS];
  uint8_t planCount, activePid, baseSpeed, rotSpeed;
  uint8_t driveSpd1, driveSpd2, accelStep;
  uint8_t burstBoost;
  int threshold;
  bool lineIsDark;
  int8_t mldir, mrdir;
  int sMin[NUM_SENSORS], sMax[NUM_SENSORS], sThr[NUM_SENSORS];
  bool calibrated;
  bool hairEnabled;
};

void saveConfig() {
  Config c;
  c.magic = CFG_MAGIC;
  memcpy(c.pid, pidProf, sizeof(pidProf));
  memcpy(c.plan, plan, sizeof(plan));
  c.planCount = planCount;
  c.activePid = activePid;
  c.baseSpeed = baseSpeed;
  c.rotSpeed = rotSpeed;
  c.driveSpd1 = driveSpd1;
  c.driveSpd2 = driveSpd2;
  c.accelStep = accelStep;
  c.burstBoost = burstBoost;
  c.threshold = threshold;
  c.lineIsDark = lineIsDark;
  c.mldir = motorLdir;
  c.mrdir = motorRdir;
  memcpy(c.sMin, sensorMin, sizeof(sensorMin));
  memcpy(c.sMax, sensorMax, sizeof(sensorMax));
  memcpy(c.sThr, sensorThr, sizeof(sensorThr));
  c.calibrated = calibrated;
  c.hairEnabled = hairEnabled;
  EEPROM.put(0, c);
  EEPROM.commit();
}

void loadConfig() {
  Config c;
  EEPROM.get(0, c);
  if (c.magic != CFG_MAGIC)
    return; // blank flash - keep the compiled-in defaults
  memcpy(pidProf, c.pid, sizeof(pidProf));
  memcpy(plan, c.plan, sizeof(plan));
  planCount = c.planCount;
  activePid = c.activePid;
  baseSpeed = c.baseSpeed;
  rotSpeed = c.rotSpeed;
  driveSpd1 = c.driveSpd1;
  driveSpd2 = c.driveSpd2;
  accelStep = c.accelStep;
  burstBoost = c.burstBoost;
  threshold = c.threshold;
  lineIsDark = c.lineIsDark;
  motorLdir = c.mldir;
  motorRdir = c.mrdir;
  memcpy(sensorMin, c.sMin, sizeof(sensorMin));
  memcpy(sensorMax, c.sMax, sizeof(sensorMax));
  memcpy(sensorThr, c.sThr, sizeof(sensorThr));
  calibrated = c.calibrated;
  hairEnabled = c.hairEnabled;
  motorL.setDir(motorLdir);
  motorR.setDir(motorRdir);
}

// ================= CORE 0: setup / loop ====
void setup() {
  Serial.begin(115200);

  // MUX select lines as raw SIO outputs so gpio_put_masked() can drive all
  // four in one write.
  gpio_init_mask(MUX_MASK);
  gpio_set_dir_out_masked(MUX_MASK);
  gpio_put_masked(MUX_MASK, 0);

  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_STOP, INPUT_PULLUP);
  pinMode(BTN_MENU, INPUT_PULLUP);
  pinMode(BTN_SET, INPUT_PULLUP);
  pinMode(FAN_PIN, OUTPUT);
  digitalWrite(FAN_PIN, LOW);
  // arm.attach(SERVO_PIN);
  // arm.write(90);

  // ADC: select the MUX output channel once and leave it selected. Nothing
  // else uses the ADC, so the input never has to be switched again.
  adc_init();
  adc_gpio_init(analogZPin);
  adc_select_input(analogZPin - 26); // GPIO28 -> ADC2

  analogWriteFreq(PWM_FREQ); // 20 kHz motor PWM
  analogWriteRange(PWM_MAX); // 0..255 duty, matches pct2pwm()

  motorL.begin();
  motorR.begin();

  EEPROM.begin(EEPROM_SIZE);
  loadConfig();
  Serial.println(calibrated ? "Loaded saved calibration from flash."
                            : "No calibration. Run Calibrate and sweep.");
  motorStop();

  rp2040.fifo.push(0); // handshake: core 1 waits for this before drawing
}

void loop() {
  // Drain commands from core 1 first so a STOP is never a frame late.
  while (rp2040.fifo.available()) {
    uint32_t cmd = rp2040.fifo.pop();
    switch (cmd) {
    case CMD_IDLE:
      stopAll();
      core0State = C0_IDLE;
      break;
    case CMD_RUN:
      startRun();
      break;
    case CMD_CALIBRATE:
      motorStop();
      core0State = C0_CALIB;
      break;
    case CMD_ANALOG:
      core0State = C0_ANALOG;
      break;
    case CMD_MOTOR_TEST:
      core0State = C0_TEST;
      break;
    case CMD_APPLY_DIR:
      motorL.setDir(motorLdir);
      motorR.setDir(motorRdir);
      break;
    }
  }

  switch (core0State) {
  case C0_RUN: {
    // Fixed-rate control loop. The scan itself now takes well under the
    // period, so without pacing the rate would float with whatever the
    // compiler and the branch mix happen to produce - and Kd, which
    // multiplies a per-iteration difference, would change meaning with it.
    // Pinning the period keeps one set of gains valid.
    static absolute_time_t nextTick;
    static bool tickInit = false;
    if (!tickInit) {
      nextTick = get_absolute_time();
      tickInit = true;
    }

    runTick();

    // Loop-rate telemetry, sampled once a second.
    static unsigned long hzT0 = 0;
    static uint16_t hzCount = 0;
    hzCount++;
    unsigned long nowMs = millis();
    if (nowMs - hzT0 >= 1000) {
      tmLoopHz = hzCount;
      hzCount = 0;
      hzT0 = nowMs;
    }

    nextTick = delayed_by_us(nextTick, CONTROL_PERIOD_US);
    if (absolute_time_diff_us(get_absolute_time(), nextTick) > 0)
      sleep_until(nextTick);
    else
      nextTick = get_absolute_time(); // overran: resync, never spiral
    break;
  }
  case C0_CALIB:
    calibrateSensors(); // blocking ~7 s; core 1 keeps drawing progress
    core0State = C0_IDLE;
    break;

  case C0_ANALOG:
    readAllChannels();
    break;

  case C0_TEST:
    motorL.drive(testL ? pct2pwm(testSpeed) : 0);
    motorR.drive(testR ? pct2pwm(testSpeed) : 0);
    readSensors(lineIsDark);
    break;

  default: // C0_IDLE - keep the sensor view live, motors off
    motorStop();
    readSensors(lineIsDark);
    break;
  }
}

// ================= CORE 1: setup / loop ====
void setup1() {
  rp2040.fifo.pop(); // wait for core 0 to finish bringing up the hardware

  Wire1.setSDA(OLED_SDA);
  Wire1.setSCL(OLED_SCL);
  Wire1.begin();
  Wire1.setClock(1000000); // fast-mode+ : a full frame in ~10 ms

  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (!oledOk) {
    // Don't trap the CPU here: core 0 must keep running the robot even with
    // a dead display. Just report it once and carry on headless.
    Serial.println("OLED init FAILED - running headless");
    return;
  }
  Serial.println("OLED initialized on I2C1");
  oled.clearDisplay();
  oled.display();
  updateOled(); // draw the menu before the first button press
}

void loop1() {
  // ---------------- RUNNING: everything non-essential is off -------------
  // The panel is put to sleep and nothing is rendered, no I2C traffic, no
  // Serial, no menu logic. Only the BACK button is polled, because it is the
  // one thing that has to work. This keeps core 1 almost entirely idle so it
  // never contends with core 0 for the flash XIP cache or the bus.
  if (tmRunning) {
    if (!displayOff) {
      if (oledOk) {
        oled.clearDisplay();
        oled.display();
        oled.ssd1306_command(SSD1306_DISPLAYOFF); // panel off, driver idle
      }
      displayOff = true;
    }

    // Simple edge-detect on BACK only. No debounce timer needed: one press
    // sends one CMD_IDLE, and any repeat is harmless.
    int b = digitalRead(BTN_STOP);
    if (b == LOW && lastBackState == HIGH)
      sendCmd(CMD_IDLE);
    lastBackState = b;

    tight_loop_contents(); // nothing else to do; let the bus stay quiet
    return;
  }

  // ---------------- IDLE: normal UI --------------------------------------
  // Reached both when the user stops the run and when core 0 stops itself
  // (plan finished, or the line stayed lost). Either way the summary is the
  // first thing shown.
  if (displayOff) {
    if (oledOk)
      oled.ssd1306_command(SSD1306_DISPLAYON);
    displayOff = false;
    uiState = S_LASTRUN;
    lastOled = 0; // redraw immediately
    // Swallow the button state so the press that stopped the run doesn't
    // immediately dismiss the summary too.
    lastBackState = digitalRead(BTN_STOP);
  }

  updateButtons();

  if (millis() - lastOled > 120) {
    lastOled = millis();
    updateOled();
  }
}
