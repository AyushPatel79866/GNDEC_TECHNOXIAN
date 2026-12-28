/*
 * 16ch_stm32f411.ino - 16-channel line follower, STM32F411CEU6 (Blackpill)
 * -------------------------------------------------------------------------
 * Single core, no radio, no RTOS. Pins are taken from stm32lfr16.ino
 * unchanged. U8g2 OLED + 4-button menu + EEPROM config, same as before.
 *
 * What is different from stm32lfr16.ino:
 *
 *  1. SWITCHBACK / HAIRPIN FIX. The old getLineError() averaged the position
 *     of EVERY lit sensor. On a fold sharper than 90 degrees both branches of
 *     the fold sit under the 16-sensor bar at the same time, so the average
 *     landed back near the middle: the robot read a hairpin as a straight,
 *     kept the wheels level and drove off the line. Lit sensors are now
 *     grouped into clusters and only the cluster that continues the previous
 *     line is steered on, so the second branch can never cancel the first.
 *
 *  2. A fold that sharp cannot be taken with differential steering at speed,
 *     so it is not attempted. When the line reaches the edge of the bar the
 *     robot brakes, then pivots in place toward the line until the centre
 *     sensors re-acquire it, then resumes PID. Tunable on-device in TURN.
 *
 *  3. Progressive speed ramp: on a straight the robot climbs a speed ladder
 *     in bursts; any movement of the error collapses the ladder at once.
 *
 *  4. Fixed-rate control loop and the OLED panel fully powered down while
 *     running, so nothing steals time from the loop on the field.
 *
 * WIRING (unchanged from stm32lfr16.ino)
 *   OLED  I2C1 / Wire : SDA PB7   SCL PB6   addr 0x3C
 *   BUTTONS           : UP PA4   SELECT PA3   DOWN PA5   BACK PA7
 *   MUX               : S0 PB15  S1 PB14  S2 PB13  S3 PB12   SIG PA2
 *   MOTORS            : L PB4/PB5   R PA9/PA8      LED PC13 (active LOW)
 *
 * Board : STM32F411 (STM32duino / Arduino_Core_STM32)
 * Libs  : EEPROM, IWatchdog, U8g2, Wire
 */

#include <EEPROM.h>
#include <IWatchdog.h>
#include <U8g2lib.h>
#include <Wire.h>

// #########################################################################
// #                              TUNING                                   #
// #  Everything here is safe to change. The TURN and SPEED screens let you #
// #  change the most important ones on the robot without recompiling.      #
// #########################################################################

// ---- Progressive speed ramp -------------------------------------------
// While the line stays straight the robot climbs a ladder: boost for
// RAMP_STAGE_MS, ease back to the set speed for RAMP_SETTLE_MS, and if it is
// STILL straight climb one rung and boost harder.
//   set speed -> +RAMP_STEP -> +2*RAMP_STEP -> ... up to RAMP_MAX_SPEED
#define RAMP_MAX_SPEED 100 // % hard ceiling for any stage
#define RAMP_STEP 10       // % added per rung
#define RAMP_STAGE_MS 500  // how long one boost lasts
#define RAMP_SETTLE_MS 150 // ease-off gap between boosts
#define RAMP_ARM_MS 200    // straight time required before the first boost
#define RAMP_MAX_STAGE 5   // stop climbing after this many rungs

// What counts as "the error is not changing": the peak-to-peak spread of the
// error over the current calm spell, not a per-loop derivative. Peak-to-peak
// means the same thing whatever the loop rate happens to be.
#define RAMP_ERR_ABS 14.0f  // |error| still considered centred
#define RAMP_ERR_BAND 10.0f // peak-to-peak error allowed while calm
#define RAMP_EDGE_GUARD 2   // outer sensors this many in from each end kill it

// ---- Switchback / hairpin --------------------------------------------
// HAIR_ERR is how far out the line has to be before the turn is treated as
// too sharp to steer through. sensorPos runs to +/-90, so 66 means "the line
// has reached the outer three sensors". Raise it if normal corners are
// pivoting; lower it if hairpins are still being missed.
#define HAIR_ERR 66.0f      // |error| that declares a hairpin
#define HAIR_CONFIRM_MS 12  // must persist this long (noise reject)
#define HAIR_MAX_ON 8       // more sensors than this = junction, not a fold
#define HAIR_BRAKE_MS 60    // reverse-brake burst before the pivot
#define HAIR_BRAKE_PCT 45   // % reverse during that burst
#define HAIR_PIVOT_MIN_MS 90 // pivot at least this long before looking again
#define HAIR_PIVOT_MAX_MS 1400 // give up and hand back to recovery
#define HAIR_SETTLE_MS 40   // straight nudge after the pivot lands

// ---- Control loop ------------------------------------------------------
// Kd multiplies the change in error between iterations, so a loop whose rate
// drifts silently retunes the robot. The loop is paced to this period; if a
// scan ever overruns it the pacing resets instead of trying to catch up.
#define CONTROL_PERIOD_US 1000

// ---- Sensor scan -------------------------------------------------------
#define MUX_SETTLE_US 12 // MUX Ron * (ADC sample cap + cable) settling
#define CLUSTER_GAP 1    // lit runs this far apart still count as one line

// Draw the run screen while following? Off by default: the I2C transfer and
// the redraw are the single biggest thing competing with the control loop on
// a one-core part, and you cannot read it at speed anyway. The full run
// summary is shown the moment you stop.
#define RUN_OLED 0

// #########################################################################
// #                          END OF TUNING                                #
// #########################################################################

// ============================================================================
// OLED  (SSD1306 128x64, hardware I2C on default Wire: SDA=PB7, SCL=PB6)
// ============================================================================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);

// ============================================================================
// PINS  (identical to stm32lfr16.ino)
// ============================================================================
#define right_motor_IN1 PA9
#define right_motor_IN2 PA8
#define left_motor_IN1 PB4
#define left_motor_IN2 PB5

#define BUTTON_UP_PIN PA4
#define BUTTON_SELECT_PIN PA3
#define BUTTON_DOWN_PIN PA5
#define BUTTON_BACK_PIN PA7

#define S0 PB15
#define S1 PB14
#define S2 PB13
#define S3 PB12
#define SIG_PIN PA2

#define LED PC13 // active-LOW on Blackpill

// ============================================================================
// CONFIG & STATE
// ============================================================================
#define WATCHDOG_TIMEOUT_US 6000000UL
#define sensorNumber 16
#define SLEW_STEP_PER_MS 255
#define DIR_CHANGE_DELAY_MS 2

#define MOTOR_TEST_SPEED 50 // % for motor test

// Geometry-aware lateral weights for the 16-channel array (centered on 0).
const float sensorPos[sensorNumber] = {-90, -78, -66, -54, -42, -30, -18, -6,
                                       6,   18,  30,  42,  54,  66,  78,  90};

// ---- Sensor group masks (bit i = MUX channel i) ----
const uint16_t MASK_CENTER = 0b0000000110000000; // S7, S8
const uint16_t MASK_LEFT = 0b0000000000001111;   // S0..S3
const uint16_t MASK_RIGHT = 0b1111000000000000;  // S12..S15

// ---- Junction / recovery thresholds ----
#define JUNCTION_THRESHOLD 10
#define RECOVER_MIN_SENSORS 2
#define RECOVER_MIN_ERR 8.0f
#define RECOVER_FLIP_MS 600UL

// ---- PID profiles ----
struct PidProfile {
  float kp, ki, kd;
};
PidProfile pidProf[5] = {{2.0f, 0.000f, 10.0f},
                         {3.0f, 0.000f, 18.0f},
                         {4.5f, 0.001f, 30.0f},
                         {6.0f, 0.002f, 45.0f},
                         {8.0f, 0.005f, 60.0f}};
uint8_t activePid = 2;
uint8_t baseSpeed = 70;
uint8_t rotSpeed = 85;
bool lineIsDark = true;

// ---- Motor reverse flags ----
// Applied only at the analogWrite stage; PID math is never touched.
bool leftMotorReverse = false;
bool rightMotorReverse = true;

// ---- Runtime-editable turn / ramp settings (mirrors of the #defines) ----
bool rampEnabled = true;
bool hairEnabled = true;
uint8_t hairErr = (uint8_t)HAIR_ERR;      // trigger, in sensorPos units
uint8_t hairBrakeMs = HAIR_BRAKE_MS;      // reverse-brake burst length
uint8_t pivotSpeed = 80;                  // % used for the in-place pivot

#define I_MAX 200.0f
#define LINE_LOST_STOP_MS 2000UL

// ---- Anti-wobble ----
#define D_FILTER_ALPHA 0.4f
#define CURVE_SLOWDOWN_GAIN 0.6f
#define MIN_CURVE_PCT 55

// ---- Sensor / calibration ----
int sensorADC[sensorNumber];
bool sensorOn[sensorNumber];
uint16_t sensorMask = 0; // bit i set = sensor i sees the line
int sumOnSensor = 0;
int refADC[sensorNumber];
int minADC[sensorNumber];
int maxADC[sensorNumber];
bool calibrationValid = false;
#define CALIB_MIN_SPAN 200   // a channel "saw the line" if its span >= this
#define CALIB_MIN_GOOD 4     // calibration is valid if at least this many did
#define CALIB_TIME_MS 7000UL // 7-second sweep

float lastError = 0;
float integral = 0;

// Where the line actually is, tracked frame to frame. This is what makes a
// switchback survivable: it is the memory used to decide which of two lit
// clusters is the line we were already following.
float trackPos = 0;
bool trackValid = false;

// ---- Speed ramp state ----
uint8_t rampStage = 0;     // 0 = not ramping, 1..RAMP_MAX_STAGE
bool rampBoosting = false; // true = mid-boost, false = settling
uint32_t rampPhaseMs = 0;  // when the current phase started
uint32_t rampCalmMs = 0;   // when the line last became calm
float rampErrMin = 0, rampErrMax = 0;

// ---- Run telemetry (shown after the run, panel is off during it) ----
uint16_t tmLoopHz = 0;
uint8_t tmMaxStage = 0;
uint8_t tmMaxSpeed = 0;
uint16_t tmHairpins = 0;

// Set true whenever a setting actually changes, so EEPROM is only written
// (and the SAVE animation played) when there is something worth saving.
bool configDirty = false;

// ============================================================================
// EEPROM LAYOUT
// ============================================================================
#define EE_MAGIC_ADDR 0
#define EE_MAGIC 0xB8 // bumped: layout grew past byte 53
#define EE_ACTIVE 1
#define EE_BASE 2
#define EE_ROT 3
#define EE_DARK 4
#define EE_CALVALID 5
#define EE_REF 6   // 16 bytes -> 6..21
#define EE_PID 22  // 5 x 6 bytes -> 22..51
#define EE_LREV 52 // left  motor reverse flag
#define EE_RREV 53 // right motor reverse flag
#define EE_RAMP 54
#define EE_HAIR_EN 55
#define EE_HAIR_ERR 56
#define EE_HAIR_BRK 57
#define EE_PIVOT 58

static void eeWriteU16(int addr, uint16_t v) {
  eeprom_buffered_write_byte(addr, v & 0xFF);
  eeprom_buffered_write_byte(addr + 1, (v >> 8) & 0xFF);
}
static uint16_t eeReadU16(int addr) {
  return (uint16_t)EEPROM.read(addr) | ((uint16_t)EEPROM.read(addr + 1) << 8);
}

void saveConfig() {
  eeprom_buffer_fill();
  eeprom_buffered_write_byte(EE_MAGIC_ADDR, EE_MAGIC);
  eeprom_buffered_write_byte(EE_ACTIVE, activePid);
  eeprom_buffered_write_byte(EE_BASE, baseSpeed);
  eeprom_buffered_write_byte(EE_ROT, rotSpeed);
  eeprom_buffered_write_byte(EE_DARK, lineIsDark ? 1 : 0);
  eeprom_buffered_write_byte(EE_CALVALID, calibrationValid ? 1 : 0);
  eeprom_buffered_write_byte(EE_LREV, leftMotorReverse ? 1 : 0);
  eeprom_buffered_write_byte(EE_RREV, rightMotorReverse ? 1 : 0);
  eeprom_buffered_write_byte(EE_RAMP, rampEnabled ? 1 : 0);
  eeprom_buffered_write_byte(EE_HAIR_EN, hairEnabled ? 1 : 0);
  eeprom_buffered_write_byte(EE_HAIR_ERR, hairErr);
  eeprom_buffered_write_byte(EE_HAIR_BRK, hairBrakeMs);
  eeprom_buffered_write_byte(EE_PIVOT, pivotSpeed);
  for (int i = 0; i < sensorNumber; i++)
    eeprom_buffered_write_byte(EE_REF + i, refADC[i] / 16);
  for (int p = 0; p < 5; p++) {
    int a = EE_PID + p * 6;
    eeWriteU16(a, (uint16_t)(pidProf[p].kp * 100.0f));
    eeWriteU16(a + 2, (uint16_t)(pidProf[p].ki * 10000.0f));
    eeWriteU16(a + 4, (uint16_t)(pidProf[p].kd * 100.0f));
  }
  eeprom_buffer_flush();
}

void loadConfig() {
  if (EEPROM.read(EE_MAGIC_ADDR) != EE_MAGIC) {
    for (int i = 0; i < sensorNumber; i++) {
      minADC[i] = 0;
      maxADC[i] = 4095;
      refADC[i] = 2048;
    }
    calibrationValid = false;
    leftMotorReverse = false;
    rightMotorReverse = true;
    return;
  }
  activePid = EEPROM.read(EE_ACTIVE);
  if (activePid > 4)
    activePid = 2;
  baseSpeed = EEPROM.read(EE_BASE);
  rotSpeed = EEPROM.read(EE_ROT);
  lineIsDark = EEPROM.read(EE_DARK) != 0;
  calibrationValid = EEPROM.read(EE_CALVALID) != 0;
  leftMotorReverse = EEPROM.read(EE_LREV) != 0;
  rightMotorReverse = EEPROM.read(EE_RREV) != 0;
  rampEnabled = EEPROM.read(EE_RAMP) != 0;
  hairEnabled = EEPROM.read(EE_HAIR_EN) != 0;
  hairErr = EEPROM.read(EE_HAIR_ERR);
  if (hairErr < 30 || hairErr > 90)
    hairErr = (uint8_t)HAIR_ERR;
  hairBrakeMs = EEPROM.read(EE_HAIR_BRK);
  if (hairBrakeMs > 200)
    hairBrakeMs = HAIR_BRAKE_MS;
  pivotSpeed = EEPROM.read(EE_PIVOT);
  if (pivotSpeed < 30 || pivotSpeed > 100)
    pivotSpeed = 80;
  for (int i = 0; i < sensorNumber; i++)
    refADC[i] = EEPROM.read(EE_REF + i) * 16;
  for (int p = 0; p < 5; p++) {
    int a = EE_PID + p * 6;
    pidProf[p].kp = eeReadU16(a) / 100.0f;
    pidProf[p].ki = eeReadU16(a + 2) / 10000.0f;
    pidProf[p].kd = eeReadU16(a + 4) / 100.0f;
  }
}

// ============================================================================
// LED  (active-LOW)
// ============================================================================
inline void ledOn() { digitalWrite(LED, LOW); }
inline void ledOff() { digitalWrite(LED, HIGH); }

// ============================================================================
// MOTOR DRIVER
// ============================================================================
int pct2pwm(int p) { return constrain(p, 0, 100) * 255 / 100; }

static int slewed(int target, int applied, int maxStep) {
  if ((target > 0 && applied < 0) || (target < 0 && applied > 0))
    return 0;
  int tMag = abs(target), aMag = abs(applied);
  if (tMag <= aMag)
    return target;
  int nMag = aMag + maxStep;
  if (nMag > tMag)
    nMag = tMag;
  return (target < 0) ? -nMag : nMag;
}

// Write a signed PWM value to a motor using its two H-bridge pins.
// 'reverse' flips which pin gets the PWM, correcting physical wiring without
// touching the PID-computed sign of the command.
static void writeMotor(uint8_t pinA, uint8_t pinB, int pwm, bool reverse) {
  if (reverse)
    pwm = -pwm;
  if (pwm >= 0) {
    analogWrite(pinA, pwm);
    analogWrite(pinB, 0);
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, -pwm);
  }
}

void motor(int LPWM, int RPWM) {
  static int8_t lastLDir = 0, lastRDir = 0;
  static unsigned long lCoastT = 0, rCoastT = 0;
  static int lApplied = 0, rApplied = 0;
  static unsigned long lastSlewT = 0;

  LPWM = constrain(LPWM, -255, 255);
  RPWM = constrain(RPWM, -255, 255);

  unsigned long now = millis();
  int maxStep = (int)(now - lastSlewT) * SLEW_STEP_PER_MS;
  if (maxStep > 255)
    maxStep = 255;
  if (maxStep > 0)
    lastSlewT = now;
  LPWM = slewed(LPWM, lApplied, maxStep);
  RPWM = slewed(RPWM, rApplied, maxStep);

  int8_t lDir = (LPWM > 0) - (LPWM < 0);
  if (lDir != 0 && lastLDir != 0 && lDir != lastLDir) {
    LPWM = 0;
    lDir = 0;
  }
  if (lDir == 0 && lastLDir != 0)
    lCoastT = now;
  if (lDir != 0 && lastLDir == 0 && now - lCoastT < DIR_CHANGE_DELAY_MS) {
    LPWM = 0;
    lDir = 0;
  }
  lastLDir = lDir;

  int8_t rDir = (RPWM > 0) - (RPWM < 0);
  if (rDir != 0 && lastRDir != 0 && rDir != lastRDir) {
    RPWM = 0;
    rDir = 0;
  }
  if (rDir == 0 && lastRDir != 0)
    rCoastT = now;
  if (rDir != 0 && lastRDir == 0 && now - rCoastT < DIR_CHANGE_DELAY_MS) {
    RPWM = 0;
    rDir = 0;
  }
  lastRDir = rDir;

  lApplied = LPWM;
  rApplied = RPWM;

  writeMotor(left_motor_IN1, left_motor_IN2, LPWM, leftMotorReverse);
  writeMotor(right_motor_IN1, right_motor_IN2, RPWM, rightMotorReverse);
}

void motorStop() { motor(0, 0); }

// The slew limiter in motor() deliberately refuses to reverse through zero in
// one step. A hairpin brake has to punch straight through it, so it writes the
// bridges directly. Only ever used for a few tens of milliseconds.
static void motorRaw(int LPWM, int RPWM) {
  writeMotor(left_motor_IN1, left_motor_IN2, constrain(LPWM, -255, 255),
             leftMotorReverse);
  writeMotor(right_motor_IN1, right_motor_IN2, constrain(RPWM, -255, 255),
             rightMotorReverse);
}

// ============================================================================
// SENSORS
// ============================================================================
void selectChannel(int ch) {
  digitalWrite(S0, bitRead(ch, 0));
  digitalWrite(S1, bitRead(ch, 1));
  digitalWrite(S2, bitRead(ch, 2));
  digitalWrite(S3, bitRead(ch, 3));
}

int readChannel(int ch) {
  selectChannel(ch);
  delayMicroseconds(MUX_SETTLE_US);
  (void)analogRead(SIG_PIN); // discard: flush ADC S/H after the MUX switch
  return analogRead(SIG_PIN);
}

void readSensors() {
  sumOnSensor = 0;
  sensorMask = 0;
  for (int i = 0; i < sensorNumber; i++) {
    sensorADC[i] = readChannel(i);
    bool on =
        lineIsDark ? (sensorADC[i] > refADC[i]) : (sensorADC[i] < refADC[i]);
    sensorOn[i] = on;
    if (on) {
      sumOnSensor++;
      sensorMask |= (1u << i);
    }
  }
}

// Raw ADC of every channel (for the Analog view / calibration).
void readAnalogAll(int *out) {
  for (int i = 0; i < sensorNumber; i++)
    out[i] = readChannel(i);
}

// ============================================================================
// CLUSTERED LINE POSITION  — the switchback fix
//
// Averaging every lit sensor is what broke on the hairpin in the photo. Where
// the line folds back on itself, both legs of the fold pass under the bar at
// once: one group of sensors lights on the left, another on the right, and
// their mean lands near zero. The robot reads "dead straight" at the exact
// moment it is anything but, holds the wheels level and drives off the line.
//
// So instead of one mean, lit sensors are grouped into contiguous clusters
// (runs separated by more than CLUSTER_GAP dark channels), and only ONE
// cluster is steered on: the one nearest to where the line was on the previous
// frame. The second leg of the fold is then simply ignored - it can never pull
// the error back toward the middle - and the tracked leg is followed all the
// way out to the edge of the bar, which is what raises |error| far enough to
// trip the hairpin handler below.
// ============================================================================
#define MAX_CLUSTERS 8
static float clusterPos[MAX_CLUSTERS];
static int clusterSize[MAX_CLUSTERS];
static int clusterCount = 0;

static void buildClusters() {
  clusterCount = 0;
  int i = 0;
  while (i < sensorNumber) {
    if (!sensorOn[i]) {
      i++;
      continue;
    }
    // Start a run. Absorb following lit sensors, tolerating gaps of up to
    // CLUSTER_GAP dark channels (one dead/marginal sensor must not split a
    // line in two).
    float sum = 0;
    int cnt = 0;
    int j = i;
    int gap = 0;
    while (j < sensorNumber) {
      if (sensorOn[j]) {
        sum += sensorPos[j];
        cnt++;
        gap = 0;
      } else {
        gap++;
        if (gap > CLUSTER_GAP)
          break;
      }
      j++;
    }
    if (clusterCount < MAX_CLUSTERS) {
      clusterPos[clusterCount] = sum / cnt;
      clusterSize[clusterCount] = cnt;
      clusterCount++;
    }
    i = j;
  }
}

// Pick the cluster that continues the line we were already on.
float getLineError() {
  buildClusters();

  if (clusterCount == 0) {
    trackValid = false;
    return lastError; // hold last known direction
  }

  if (clusterCount == 1) {
    trackPos = clusterPos[0];
    trackValid = true;
    return trackPos;
  }

  // Several clusters. If we have no history, fall back to the widest one
  // (the real line is normally fatter than a stray mark).
  int best = 0;
  if (!trackValid) {
    for (int c = 1; c < clusterCount; c++)
      if (clusterSize[c] > clusterSize[best])
        best = c;
  } else {
    float bestD = fabsf(clusterPos[0] - trackPos);
    for (int c = 1; c < clusterCount; c++) {
      float d = fabsf(clusterPos[c] - trackPos);
      // Ties go to the wider cluster.
      if (d < bestD - 0.5f ||
          (fabsf(d - bestD) <= 0.5f && clusterSize[c] > clusterSize[best])) {
        bestD = d;
        best = c;
      }
    }
  }

  trackPos = clusterPos[best];
  trackValid = true;
  return trackPos;
}

// ---- Mask-based line/junction helpers ----
bool centerOnLine() { return (sensorMask & MASK_CENTER) != 0; }
bool lineLost() { return sensorMask == 0; }
bool nodeLeft() {
  return ((sensorMask & MASK_LEFT) == MASK_LEFT) && centerOnLine();
}
bool nodeRight() {
  return ((sensorMask & MASK_RIGHT) == MASK_RIGHT) && centerOnLine();
}

// ============================================================================
// BUTTONS
// ============================================================================
bool btnDown(uint8_t pin) {
  if (digitalRead(pin) != LOW)
    return false;
  delay(20);
  return digitalRead(pin) == LOW;
}

void waitRelease(uint8_t pin) {
  while (digitalRead(pin) == LOW) {
    IWatchdog.reload();
    delay(10);
  }
  delay(40);
}

// Debounced single-shot press: true once per press, waits for release.
bool btnPressed(uint8_t pin) {
  if (!btnDown(pin))
    return false;
  while (digitalRead(pin) == LOW) {
    IWatchdog.reload();
    delay(10);
  }
  delay(40);
  return true;
}

// ============================================================================
// OLED UI HELPERS
// Every screen shares a rounded title bar and a bottom hint bar.
// ============================================================================
static void uiHeader(const char *title, const char *info) {
  oled.setDrawColor(1);
  oled.drawRBox(0, 0, 128, 13, 2);
  oled.setDrawColor(0);
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(4, 10, title);
  if (info && info[0]) {
    int w = oled.getStrWidth(info);
    oled.drawStr(124 - w, 10, info);
  }
  oled.setDrawColor(1);
}

static void uiFooter(const char *hint) {
  oled.drawHLine(0, 53, 128);
  oled.setFont(u8g2_font_5x7_tf);
  oled.drawStr(2, 62, hint);
}

// Draw the 16-channel digital bar (on = filled, off = outline).
static void drawSensorBar(int y, int h) {
  for (int i = 0; i < sensorNumber; i++) {
    int x = i * 8; // 16 * 8px = 128px wide
    if (sensorOn[i])
      oled.drawBox(x, y, 7, h);
    else
      oled.drawFrame(x, y, 7, h);
  }
}

// Shared "SAVE to EEPROM" animation, then commit. Called on BACK from tabs.
void saveAnim() {
  saveConfig(); // commit first; the animation is just feedback
  oled.setFont(u8g2_font_6x10_tf);
  for (int w = 0; w <= 100; w += 10) {
    IWatchdog.reload();
    oled.clearBuffer();
    oled.drawStr(30, 14, "SAVING...");
    oled.drawFrame(14, 26, 100, 12);
    oled.drawBox(16, 28, w * 96 / 100, 8);
    oled.sendBuffer();
    delay(25);
  }
  oled.clearBuffer();
  oled.drawStr(24, 20, "SAVED");
  oled.drawLine(50, 40, 58, 48);
  oled.drawLine(58, 48, 78, 28);
  oled.drawLine(50, 41, 58, 49);
  oled.drawLine(58, 49, 78, 29);
  oled.sendBuffer();
  delay(650);
}

void saveIfDirty() {
  if (configDirty) {
    saveAnim();
    configDirty = false;
  }
}

// ============================================================================
// CALIBRATION  (7-second sweep)
// ============================================================================
void calibrate() {
  for (int i = 0; i < sensorNumber; i++) {
    minADC[i] = 4095;
    maxADC[i] = 0;
  }

  unsigned long start = millis();
  int raw[sensorNumber];

  while (millis() - start < CALIB_TIME_MS) {
    IWatchdog.reload();
    readAnalogAll(raw);
    for (int i = 0; i < sensorNumber; i++) {
      if (raw[i] < minADC[i])
        minADC[i] = raw[i];
      if (raw[i] > maxADC[i])
        maxADC[i] = raw[i];
    }
    int pct = (millis() - start) * 100 / CALIB_TIME_MS;
    oled.clearBuffer();
    uiHeader("CALIBRATE", "7s");
    oled.setFont(u8g2_font_5x7_tf);
    oled.drawStr(2, 22, "Sweep over line...");
    oled.drawFrame(4, 26, 120, 8);
    oled.drawBox(6, 28, pct * 116 / 100, 4);
    for (int i = 0; i < sensorNumber; i++) {
      int h = map(raw[i], 0, 4095, 0, 22);
      oled.drawBox(i * 8, 52 - h, 7, h);
    }
    oled.sendBuffer();

    if (digitalRead(BUTTON_BACK_PIN) == LOW) {
      waitRelease(BUTTON_BACK_PIN);
      return;
    }
  }

  // A channel is "good" only if it actually saw both line and background
  // during the sweep. Outer feelers often never cross the line, so we require
  // ENOUGH good channels, not all. Weak channels inherit a safe threshold
  // derived from the good ones so they don't false-trigger.
  int goodCount = 0;
  long sumGoodRef = 0;
  int clipped = 0;
  for (int i = 0; i < sensorNumber; i++) {
    if (maxADC[i] >= 4090)
      clipped++;
    if (maxADC[i] - minADC[i] >= CALIB_MIN_SPAN) {
      refADC[i] = (minADC[i] + maxADC[i]) / 2;
      sumGoodRef += refADC[i];
      goodCount++;
    }
  }
  if (goodCount > 0) {
    int avgRef = sumGoodRef / goodCount;
    for (int i = 0; i < sensorNumber; i++)
      if (maxADC[i] - minADC[i] < CALIB_MIN_SPAN)
        refADC[i] = avgRef;
  }
  calibrationValid = (goodCount >= CALIB_MIN_GOOD);

  oled.clearBuffer();
  uiHeader("CALIBRATE", calibrationValid ? "OK" : "WEAK");
  oled.setFont(u8g2_font_6x10_tf);
  char l1[24];
  snprintf(l1, sizeof(l1), "%d/%d channels ok", goodCount, sensorNumber);
  oled.drawStr(2, 28, calibrationValid ? "Calibration OK" : "WEAK signal!");
  oled.drawStr(2, 40, l1);
  if (clipped) {
    // Pegged at full scale = the ADC ran out of range, so line and background
    // are indistinguishable there. Almost always too much light, or sensors
    // fed from a rail the ADC cannot reach.
    oled.setFont(u8g2_font_5x7_tf);
    char l2[24];
    snprintf(l2, sizeof(l2), "CLIP on %d ch!", clipped);
    oled.drawStr(2, 50, l2);
  }
  oled.sendBuffer();
  delay(clipped ? 2200 : 1200);

  saveAnim();          // calibrate always produces a new result -> always save
  configDirty = false; // just saved
}
// ============================================================================
// SPEED RAMP
//
// The gate is deliberately asymmetric: climbing a rung takes sustained calm,
// but ANY movement of the error collapses the ladder to stage 0 on that very
// iteration. That asymmetry is what lets the robot sprint down a straight and
// still make the corner at the end of it.
// ============================================================================
void rampReset() {
  rampStage = 0;
  rampBoosting = false;
  rampPhaseMs = 0;
  rampCalmMs = 0;
}

uint8_t rampSpeed(uint8_t setPct, float err) {
  if (!rampEnabled)
    return setPct;

  uint32_t now = millis();

  // Off-centre -> not a straight.
  if (fabsf(err) > RAMP_ERR_ABS) {
    rampReset();
    return setPct;
  }

  // Line touching the outer sensors means something is about to happen even if
  // the centroid still looks calm. Never boost into that.
  for (int i = 0; i < RAMP_EDGE_GUARD; i++) {
    if (sensorOn[i] || sensorOn[sensorNumber - 1 - i]) {
      rampReset();
      return setPct;
    }
  }

  if (rampCalmMs == 0) { // start of a possible straight
    rampCalmMs = now;
    rampErrMin = rampErrMax = err;
    return setPct;
  }

  if (err < rampErrMin)
    rampErrMin = err;
  if (err > rampErrMax)
    rampErrMax = err;

  // The error wandered during this spell -> the line is turning.
  if (rampErrMax - rampErrMin > RAMP_ERR_BAND) {
    rampReset();
    return setPct;
  }

  if (now - rampCalmMs < RAMP_ARM_MS)
    return setPct; // calm, but not for long enough yet

  if (rampStage == 0) { // first boost of this straight
    rampStage = 1;
    rampBoosting = true;
    rampPhaseMs = now;
  } else if (rampBoosting) {
    if (now - rampPhaseMs >= RAMP_STAGE_MS) { // boost over -> ease off
      rampBoosting = false;
      rampPhaseMs = now;
    }
  } else {
    if (now - rampPhaseMs >= RAMP_SETTLE_MS) { // settled and still straight
      if (rampStage < RAMP_MAX_STAGE)
        rampStage++; // climb one rung
      rampBoosting = true;
      rampPhaseMs = now;
    }
  }

  if (!rampBoosting)
    return setPct; // the settle phase runs at the plain set speed

  int spd = (int)setPct + (int)rampStage * RAMP_STEP;
  if (spd > RAMP_MAX_SPEED)
    spd = RAMP_MAX_SPEED;
  return (uint8_t)spd;
}

// ============================================================================
// SWITCHBACK HANDLER
//
// The turn in the photo folds back tighter than 90 degrees. No amount of PID
// gain gets a robot round it at speed: the wheelbase simply cannot arc that
// tightly, and by the time the outer sensors see the line the fold is already
// under the chassis. The only reliable way through is to stop translating and
// rotate on the spot.
//
// isHairpin() decides. The line has to be right out at the edge of the bar,
// and only a few sensors may be lit - a wide pattern means a junction or a
// crossing, and those must keep going straight, not pivot.
// ============================================================================
static bool isHairpin(float err) {
  if (!hairEnabled)
    return false;
  if (sumOnSensor == 0 || sumOnSensor > HAIR_MAX_ON)
    return false;
  if (fabsf(err) < (float)hairErr)
    return false;
  // A real fold puts the line on one side only. If both outer groups are lit
  // this is a crossing, so leave it to the junction logic.
  bool leftEdge = sensorOn[0] || sensorOn[1] || sensorOn[2];
  bool rightEdge =
      sensorOn[sensorNumber - 1] || sensorOn[sensorNumber - 2] ||
      sensorOn[sensorNumber - 3];
  if (leftEdge && rightEdge)
    return false;
  return true;
}

// Brake hard, pivot in place toward the line, resume. dir: +1 = line is to the
// right, so rotate right; -1 = rotate left.
// Returns false if BACK was pressed (the caller must stop).
static bool takeHairpin(int dir) {
  tmHairpins++;

  // 1. Kill the forward momentum. Slew limiting is bypassed on purpose here:
  //    a gentle ramp down would coast us clean past the fold.
  motorRaw(-pct2pwm(HAIR_BRAKE_PCT), -pct2pwm(HAIR_BRAKE_PCT));
  uint32_t t0 = millis();
  while (millis() - t0 < hairBrakeMs) {
    IWatchdog.reload();
    if (digitalRead(BUTTON_BACK_PIN) == LOW)
      return false;
  }
  motorRaw(0, 0);

  // 2. Pivot in place toward the line. Counter-rotating both wheels turns the
  //    robot about its own centre, so the sensor bar sweeps across the fold
  //    instead of driving away from it.
  int s = pct2pwm(pivotSpeed);
  motorRaw(dir > 0 ? s : -s, dir > 0 ? -s : s);

  t0 = millis();
  bool found = false;
  while (millis() - t0 < HAIR_PIVOT_MAX_MS) {
    IWatchdog.reload();
    if (digitalRead(BUTTON_BACK_PIN) == LOW)
      return false;

    readSensors();
    // Ignore the first stretch: we start ON the line we came in on, so looking
    // immediately would "find" it at once and pivot nowhere.
    if (millis() - t0 < HAIR_PIVOT_MIN_MS)
      continue;

    // Landed when a centre sensor has the line and the pattern is narrow
    // enough to actually follow.
    if (centerOnLine() && sumOnSensor <= HAIR_MAX_ON) {
      found = true;
      break;
    }
  }
  motorRaw(0, 0);

  if (found) {
    // 3. Straighten up briefly so the PID restarts already pointing down the
    //    new leg rather than still swinging.
    int f = pct2pwm(baseSpeed) / 2;
    motorRaw(f, f);
    t0 = millis();
    while (millis() - t0 < HAIR_SETTLE_MS) {
      IWatchdog.reload();
      if (digitalRead(BUTTON_BACK_PIN) == LOW)
        return false;
    }
    motorRaw(0, 0);
  }

  // Whatever happened, the old PID history describes a different line now.
  integral = 0;
  lastError = 0;
  trackValid = false;
  rampReset();
  return true;
}
// ============================================================================
// MOTOR TEST  (4-item sub-menu, all press-based, saves on BACK if changed)
// ============================================================================
#define MT_FORWARD 0
#define MT_BACKWARD 1
#define MT_LPOL 2
#define MT_RPOL 3

static void drawMotorTestMenu(int sel, bool running) {
  const char *items[4] = {"Motor Forward", "Motor Backward", "Left Polarity",
                          "Right Polarity"};
  oled.clearBuffer();
  uiHeader("MOTOR TEST", "");
  oled.setFont(u8g2_font_6x10_tf);
  for (int i = 0; i < 4; i++) {
    int y = 23 + i * 10;
    if (i == sel) {
      oled.drawRBox(0, y - 9, 128, 11, 2);
      oled.setDrawColor(0);
    }
    oled.drawStr(3, y, items[i]);
    const char *val;
    if (i == MT_LPOL)
      val = leftMotorReverse ? "REV" : "NORM";
    else if (i == MT_RPOL)
      val = rightMotorReverse ? "REV" : "NORM";
    else
      val = (running && sel == i) ? "RUN" : "off";
    int w = oled.getStrWidth(val);
    oled.drawStr(124 - w, y, val);
    oled.setDrawColor(1);
  }
  uiFooter("SEL run/flip  BK exit");
  oled.sendBuffer();
}

void motorTest() {
  int sel = 0;
  bool running = false;
  int spd = pct2pwm(MOTOR_TEST_SPEED);

  while (1) {
    IWatchdog.reload();

    if (running && sel == MT_FORWARD)
      motor(spd, spd);
    else if (running && sel == MT_BACKWARD)
      motor(-spd, -spd);
    else
      motorStop();

    drawMotorTestMenu(sel, running);

    if (btnPressed(BUTTON_UP_PIN)) {
      sel = (sel + 3) % 4;
      running = false;
      motorStop();
    } else if (btnPressed(BUTTON_DOWN_PIN)) {
      sel = (sel + 1) % 4;
      running = false;
      motorStop();
    } else if (btnPressed(BUTTON_SELECT_PIN)) {
      switch (sel) {
      case MT_FORWARD:
      case MT_BACKWARD:
        running = !running;
        break;
      case MT_LPOL:
        leftMotorReverse = !leftMotorReverse;
        configDirty = true;
        break;
      case MT_RPOL:
        rightMotorReverse = !rightMotorReverse;
        configDirty = true;
        break;
      }
    } else if (btnPressed(BUTTON_BACK_PIN)) {
      motorStop();
      saveIfDirty();
      return;
    }
  }
}

// ============================================================================
// SENSOR VIEW (digital) — on/off state of all 16 channels
// ============================================================================
void screenSensors() {
  while (1) {
    IWatchdog.reload();
    readSensors();
    float e = getLineError();
    oled.clearBuffer();
    uiHeader("SENSORS", sumOnSensor ? "LINE" : "--");
    drawSensorBar(16, 24);
    oled.drawVLine(64, 15, 26); // center guide
    oled.setFont(u8g2_font_5x7_tf);
    char buf[10];
    dtostrf(e, 0, 1, buf);
    char line[30];
    // grp = how many separate line clusters are under the bar. On the hairpin
    // this reads 2, which is the whole reason the old averaging failed.
    snprintf(line, sizeof(line), "on:%d grp:%d err:%s", sumOnSensor,
             clusterCount, buf);
    oled.drawStr(2, 50, line);
    uiFooter("BACK = exit");
    oled.sendBuffer();

    if (btnPressed(BUTTON_BACK_PIN))
      return; // view-only
  }
}

// ============================================================================
// ANALOG VIEW — raw 12-bit ADC of all 16 channels as a 4x4 numeric grid.
// ============================================================================
void screenAnalog() {
  int raw[sensorNumber];
  while (1) {
    IWatchdog.reload();
    readAnalogAll(raw);

    oled.clearBuffer();
    uiHeader("ANALOG", "ch0-15");
    oled.setFont(u8g2_font_5x7_tf);
    for (int i = 0; i < sensorNumber; i++) {
      int col = i % 4;
      int row = i / 4;
      int cx = col * 32; // 4 columns, 32px each
      int y = 22 + row * 9;
      char b[6];
      snprintf(b, sizeof(b), "%4d", raw[i]);
      int w = oled.getStrWidth(b);
      oled.drawStr(cx + 30 - w, y, b); // right-align in column
    }
    uiFooter("BACK = exit");
    oled.sendBuffer();

    if (btnPressed(BUTTON_BACK_PIN))
      return; // view-only
  }
}

// ============================================================================
// PID EDITOR
// ============================================================================
void screenPid() {
  int field = 0; // 0 profile, 1 kp, 2 ki, 3 kd
  bool editing = false;
  const char *lbl[4] = {"Profile", "Kp", "Ki", "Kd"};

  while (1) {
    IWatchdog.reload();
    oled.clearBuffer();
    char info[6];
    snprintf(info, sizeof(info), "P%d", activePid + 1);
    uiHeader("PID EDIT", info);
    oled.setFont(u8g2_font_6x10_tf);
    char val[4][12];
    snprintf(val[0], 12, "PID %d", activePid + 1);
    dtostrf(pidProf[activePid].kp, 0, 2, val[1]);
    dtostrf(pidProf[activePid].ki, 0, 4, val[2]);
    dtostrf(pidProf[activePid].kd, 0, 1, val[3]);
    for (int i = 0; i < 4; i++) {
      int y = 23 + i * 10;
      if (i == field) {
        if (editing) {
          oled.drawRBox(0, y - 9, 128, 11, 2);
          oled.setDrawColor(0);
        } else {
          oled.drawRFrame(0, y - 9, 128, 11, 2);
        }
      }
      oled.drawStr(3, y, lbl[i]);
      int w = oled.getStrWidth(val[i]);
      oled.drawStr(124 - w, y, val[i]);
      oled.setDrawColor(1);
    }
    uiFooter(editing ? "SEL ok  U/D +/-" : "SEL edit  BK save");
    oled.sendBuffer();

    if (btnPressed(BUTTON_SELECT_PIN)) {
      editing = !editing;
    } else if (btnPressed(BUTTON_UP_PIN)) {
      if (!editing)
        field = (field + 3) % 4;
      else {
        switch (field) {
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
        configDirty = true;
      }
    } else if (btnPressed(BUTTON_DOWN_PIN)) {
      if (!editing)
        field = (field + 1) % 4;
      else {
        switch (field) {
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
        configDirty = true;
      }
    } else if (btnPressed(BUTTON_BACK_PIN)) {
      if (editing)
        editing = false;
      else {
        saveIfDirty();
        return;
      }
    }
  }
}

// ============================================================================
// SPEED EDITOR  (follow / rotate / ramp on-off)
// ============================================================================
void screenSpeed() {
  int field = 0;
  bool editing = false;

  while (1) {
    IWatchdog.reload();
    oled.clearBuffer();
    uiHeader("SPEED", rampEnabled ? "RAMP" : "flat");
    oled.setFont(u8g2_font_6x10_tf);

    for (int i = 0; i < 2; i++) {
      int v = (i == 0) ? baseSpeed : rotSpeed;
      int y = 24 + i * 16;
      if (i == field) {
        if (editing)
          oled.drawRFrame(1, y - 10, 126, 18, 3);
        else
          oled.drawBox(0, y - 9, 2, 16);
      }
      oled.drawStr(5, y, i == 0 ? "Follow" : "Rotate");
      char b[6];
      snprintf(b, 6, "%d%%", v);
      int w = oled.getStrWidth(b);
      oled.drawStr(120 - w, y, b);
      int by = y + 3;
      oled.drawFrame(4, by, 120, 5);
      int pw = 118 * v / 100;
      if (pw > 0)
        oled.drawBox(5, by + 1, max(2, pw), 3);
    }

    // Ramp row: shows where the ladder tops out at the current follow speed.
    int y = 24 + 2 * 16;
    if (field == 2) {
      if (editing)
        oled.drawRFrame(1, y - 10, 126, 13, 3);
      else
        oled.drawBox(0, y - 9, 2, 11);
    }
    oled.drawStr(5, y, "Ramp");
    char rb[16];
    if (rampEnabled) {
      int top = baseSpeed + RAMP_MAX_STAGE * RAMP_STEP;
      if (top > RAMP_MAX_SPEED)
        top = RAMP_MAX_SPEED;
      snprintf(rb, sizeof(rb), "->%d%%", top);
    } else {
      strncpy(rb, "OFF", sizeof(rb));
    }
    int rw = oled.getStrWidth(rb);
    oled.drawStr(120 - rw, y, rb);

    uiFooter(editing ? "SEL ok  U/D +/-" : "SEL edit  BK save");
    oled.sendBuffer();

    if (btnPressed(BUTTON_SELECT_PIN)) {
      editing = !editing;
    } else if (btnPressed(BUTTON_UP_PIN)) {
      if (!editing)
        field = (field + 2) % 3;
      else {
        if (field == 0)
          baseSpeed = min(100, baseSpeed + 5);
        else if (field == 1)
          rotSpeed = min(100, rotSpeed + 5);
        else
          rampEnabled = !rampEnabled;
        configDirty = true;
      }
    } else if (btnPressed(BUTTON_DOWN_PIN)) {
      if (!editing)
        field = (field + 1) % 3;
      else {
        if (field == 0)
          baseSpeed = max(0, baseSpeed - 5);
        else if (field == 1)
          rotSpeed = max(0, rotSpeed - 5);
        else
          rampEnabled = !rampEnabled;
        configDirty = true;
      }
    } else if (btnPressed(BUTTON_BACK_PIN)) {
      if (editing)
        editing = false;
      else {
        saveIfDirty();
        return;
      }
    }
  }
}

// ============================================================================
// TURN EDITOR — the switchback settings, tunable at the track
// ============================================================================
void screenTurn() {
  int field = 0; // 0 enable, 1 trigger, 2 pivot speed, 3 brake ms
  bool editing = false;
  const char *lbl[4] = {"Hairpin", "Trigger", "Pivot", "Brake"};

  while (1) {
    IWatchdog.reload();
    oled.clearBuffer();
    uiHeader("TURN", hairEnabled ? "ON" : "OFF");
    oled.setFont(u8g2_font_6x10_tf);

    char val[4][10];
    strncpy(val[0], hairEnabled ? "ON" : "OFF", 10);
    snprintf(val[1], 10, "%d", hairErr);
    snprintf(val[2], 10, "%d%%", pivotSpeed);
    snprintf(val[3], 10, "%dms", hairBrakeMs);

    for (int i = 0; i < 4; i++) {
      int y = 23 + i * 10;
      if (i == field) {
        if (editing) {
          oled.drawRBox(0, y - 9, 128, 11, 2);
          oled.setDrawColor(0);
        } else {
          oled.drawRFrame(0, y - 9, 128, 11, 2);
        }
      }
      oled.drawStr(3, y, lbl[i]);
      int w = oled.getStrWidth(val[i]);
      oled.drawStr(124 - w, y, val[i]);
      oled.setDrawColor(1);
    }
    uiFooter(editing ? "SEL ok  U/D +/-" : "SEL edit  BK save");
    oled.sendBuffer();

    int dir = 0;
    if (btnPressed(BUTTON_SELECT_PIN)) {
      editing = !editing;
    } else if (btnPressed(BUTTON_UP_PIN)) {
      if (!editing)
        field = (field + 3) % 4;
      else
        dir = +1;
    } else if (btnPressed(BUTTON_DOWN_PIN)) {
      if (!editing)
        field = (field + 1) % 4;
      else
        dir = -1;
    } else if (btnPressed(BUTTON_BACK_PIN)) {
      if (editing)
        editing = false;
      else {
        saveIfDirty();
        return;
      }
    }

    if (dir != 0) {
      switch (field) {
      case 0:
        hairEnabled = !hairEnabled;
        break;
      case 1:
        hairErr = constrain((int)hairErr + dir * 6, 30, 90);
        break;
      case 2:
        pivotSpeed = constrain((int)pivotSpeed + dir * 5, 30, 100);
        break;
      case 3:
        hairBrakeMs = constrain((int)hairBrakeMs + dir * 10, 0, 200);
        break;
      }
      configDirty = true;
    }
  }
}

// ============================================================================
// LINE COLOR — toggle then save
// ============================================================================
void screenLineColor() {
  while (1) {
    IWatchdog.reload();
    oled.clearBuffer();
    uiHeader("LINE COLOR", lineIsDark ? "BLK" : "WHT");
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(4, 30, "Line is:");
    oled.drawRBox(60, 20, 60, 13, 2);
    oled.setDrawColor(0);
    oled.drawStr(66, 30, lineIsDark ? "BLACK" : "WHITE");
    oled.setDrawColor(1);
    oled.setFont(u8g2_font_5x7_tf);
    oled.drawStr(4, 46, "SEL = toggle");
    uiFooter("SEL toggle  BK save");
    oled.sendBuffer();

    if (btnPressed(BUTTON_SELECT_PIN)) {
      lineIsDark = !lineIsDark;
      configDirty = true;
    } else if (btnPressed(BUTTON_BACK_PIN)) {
      saveIfDirty();
      return;
    }
  }
}
// ============================================================================
// LINE FOLLOWING
// ============================================================================
#if RUN_OLED
static void drawRunScreen(float err) {
  oled.clearBuffer();
  char info[8];
  snprintf(info, sizeof(info), "P%d%s", activePid + 1,
           rampBoosting ? "+" : "");
  uiHeader("RUN", info);

  drawSensorBar(16, 9);

  int y = 34;
  oled.drawHLine(4, y, 120);
  oled.drawVLine(64, y - 2, 5); // center tick
  int mx = 64 + constrain((int)(err * 60 / 95), -60, 60);
  oled.drawDisc(mx, y, 3);

  oled.setFont(u8g2_font_5x7_tf);
  char line[30];
  snprintf(line, sizeof(line), "on:%d g:%d st:%d", sumOnSensor, clusterCount,
           rampStage);
  oled.drawStr(2, 50, line);
  uiFooter("BACK = STOP");
  oled.sendBuffer();
}
#endif

// Post-run summary. The panel is off during the run, so this is where the
// telemetry finally gets shown.
static void drawLastRun() {
  oled.clearBuffer();
  uiHeader("LAST RUN", "");
  oled.setFont(u8g2_font_6x10_tf);
  char b[26];
  snprintf(b, sizeof(b), "Loop  %u Hz", (unsigned)tmLoopHz);
  oled.drawStr(4, 24, b);
  snprintf(b, sizeof(b), "Ramp  st%u  %u%%", (unsigned)tmMaxStage,
           (unsigned)tmMaxSpeed);
  oled.drawStr(4, 35, b);
  snprintf(b, sizeof(b), "Hairpins  %u", (unsigned)tmHairpins);
  oled.drawStr(4, 46, b);
  uiFooter("any key = menu");
  oled.sendBuffer();

  while (1) {
    IWatchdog.reload();
    if (btnPressed(BUTTON_BACK_PIN) || btnPressed(BUTTON_SELECT_PIN) ||
        btnPressed(BUTTON_UP_PIN) || btnPressed(BUTTON_DOWN_PIN))
      return;
  }
}

void runFollow() {
  if (!calibrationValid) {
    oled.clearBuffer();
    uiHeader("FOLLOW", "");
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(2, 30, "Not calibrated!");
    oled.drawStr(2, 44, "Run Calibrate 1st");
    oled.sendBuffer();
    delay(1500);
    return;
  }

  // countdown
  for (int c = 3; c > 0; c--) {
    IWatchdog.reload();
    oled.clearBuffer();
    oled.setFont(u8g2_font_logisoso32_tn);
    char b[4];
    snprintf(b, 4, "%d", c);
    oled.drawStr(52, 50, b);
    oled.sendBuffer();
    delay(600);
  }

  // Nothing that is not needed on the field runs from here on. The panel is
  // powered down entirely: on a single-core part the I2C frame is the biggest
  // thing that can steal time from the control loop, and switching the panel
  // off is stronger than merely not drawing to it.
#if !RUN_OLED
  oled.setPowerSave(1);
#endif
  ledOn();

  integral = 0;
  lastError = 0;
  trackValid = false;
  float dFiltered = 0;
  float lastStrongError = 0;

  unsigned long lostSince = 0;
  unsigned long flipSince = 0;
  unsigned long hairSince = 0;
  int8_t recoverDir = 0;
  bool flipped = false;

  rampReset();
  tmMaxStage = 0;
  tmMaxSpeed = 0;
  tmHairpins = 0;

  PidProfile p = pidProf[activePid];

  // Loop pacing. Kd multiplies the change in error between iterations, so the
  // loop is held at a fixed period rather than free-running: otherwise the
  // effective D gain would change with whatever the scan happened to cost.
  uint32_t nextTick = micros();
  uint32_t hzT0 = millis();
  uint32_t hzCount = 0;
#if RUN_OLED
  unsigned long lastDraw = 0;
#endif

  while (1) {
    IWatchdog.reload();
    if (digitalRead(BUTTON_BACK_PIN) == LOW) {
      motorStop();
      waitRelease(BUTTON_BACK_PIN);
      break;
    }

    readSensors();

    // ---- Line-lost recovery ----------------------------------------
    if (sumOnSensor == 0) {
      rampReset();
      trackValid = false;
      if (lostSince == 0) {
        lostSince = millis();
        flipSince = millis();
        flipped = false;
        recoverDir = (lastStrongError >= 0) ? 1 : -1;
      }
      if (millis() - lostSince > LINE_LOST_STOP_MS) {
        motorStop();
        break;
      }
      if (!flipped && millis() - flipSince > RECOVER_FLIP_MS) {
        recoverDir = -recoverDir;
        flipSince = millis();
        flipped = true;
      }
      int s = pct2pwm(rotSpeed) / 2;
      if (recoverDir > 0)
        motor(s, -s);
      else
        motor(-s, s);
      continue;
    }
    lostSince = 0;
    flipped = false;

    float error = getLineError();

    // ---- Switchback ------------------------------------------------
    // Confirmed over a few consecutive iterations so a single noisy scan at
    // the edge of the bar cannot trigger a pivot mid-straight.
    if (isHairpin(error)) {
      if (hairSince == 0)
        hairSince = millis();
      if (millis() - hairSince >= HAIR_CONFIRM_MS) {
        hairSince = 0;
        lastStrongError = error;
        if (!takeHairpin(error > 0 ? +1 : -1)) {
          motorStop();
          waitRelease(BUTTON_BACK_PIN);
          break;
        }
        dFiltered = 0;
        nextTick = micros(); // the pivot blew past the schedule
        continue;
      }
    } else {
      hairSince = 0;
    }

    // ---- Junction straight-through ---------------------------------
    if (sumOnSensor >= JUNCTION_THRESHOLD || nodeLeft() || nodeRight()) {
      integral = 0;
      dFiltered = 0;
      lastError = 0;
      rampReset();
      int s = pct2pwm(baseSpeed);
      motor(s, s);
    } else {
      if (sumOnSensor >= RECOVER_MIN_SENSORS && fabsf(error) > RECOVER_MIN_ERR)
        lastStrongError = error;

      integral = constrain(integral + error, -I_MAX, I_MAX);
      dFiltered = D_FILTER_ALPHA * (error - lastError) +
                  (1.0f - D_FILTER_ALPHA) * dFiltered;
      lastError = error;
      float out = p.kp * error + p.ki * integral + p.kd * dFiltered;

      uint8_t usePct = rampSpeed(baseSpeed, error);
      if (rampStage > tmMaxStage)
        tmMaxStage = rampStage;
      if (usePct > tmMaxSpeed)
        tmMaxSpeed = usePct;

      int base = pct2pwm(usePct) - (int)(fabsf(error) * CURVE_SLOWDOWN_GAIN);
      int floorP = pct2pwm(min((int)usePct, MIN_CURVE_PCT));
      if (base < floorP)
        base = floorP;

      int l = base + (int)out;
      int r = base - (int)out;

      // Headroom preservation. At high speed the outer wheel saturates at 255
      // long before the inner one bottoms out, so the differential the PID
      // asked for gets silently clipped - exactly when it matters most.
      // Shifting both wheels down keeps the full differential.
      int over = max(l, r) - 255;
      if (over > 0) {
        l -= over;
        r -= over;
      }

      motor(constrain(l, -255, 255), constrain(r, -255, 255));
    }

    hzCount++;
    if (millis() - hzT0 >= 1000) {
      tmLoopHz = hzCount;
      hzCount = 0;
      hzT0 = millis();
    }

#if RUN_OLED
    if (millis() - lastDraw > 200) {
      lastDraw = millis();
      drawRunScreen(error);
    }
#endif

    // Hold the fixed period. If a scan overran it, resync instead of trying to
    // catch up with a burst of back-to-back iterations.
    nextTick += CONTROL_PERIOD_US;
    int32_t slack = (int32_t)(nextTick - micros());
    if (slack > 0)
      delayMicroseconds(slack);
    else
      nextTick = micros();
  }

  motorStop();
  ledOff();
#if !RUN_OLED
  oled.setPowerSave(0);
#endif
  drawLastRun();
}

// ============================================================================
// MENU  (scrolling list with inline live values + scrollbar)
// ============================================================================
enum MenuId {
  MI_FOLLOW = 0,
  MI_CALIB,
  MI_SENSOR,
  MI_ANALOG,
  MI_MOTOR,
  MI_PID,
  MI_SPEED,
  MI_TURN,
  MI_LINE,
  MENU_N
};
const char *menuNames[MENU_N] = {"Follow", "Calibrate",  "Sensor", "Analog",
                                 "Motor Test", "PID",    "Speed",  "Turn",
                                 "Line Color"};

int menuSel = 0;
int menuTop = 0;

static void menuValue(int i, char *buf, int n) {
  buf[0] = 0;
  switch (i) {
  case MI_CALIB:
    strncpy(buf, calibrationValid ? "OK" : "--", n);
    break;
  case MI_MOTOR:
    snprintf(buf, n, "%c/%c", leftMotorReverse ? 'R' : 'N',
             rightMotorReverse ? 'R' : 'N');
    break;
  case MI_PID:
    snprintf(buf, n, "P%d", activePid + 1);
    break;
  case MI_SPEED:
    snprintf(buf, n, "%d%%", baseSpeed);
    break;
  case MI_TURN:
    strncpy(buf, hairEnabled ? "ON" : "OFF", n);
    break;
  case MI_LINE:
    strncpy(buf, lineIsDark ? "BLK" : "WHT", n);
    break;
  }
}

void drawTopMenu() {
  oled.clearBuffer();
  char info[6];
  snprintf(info, sizeof(info), "P%d", activePid + 1);
  uiHeader("MENU", info);

  const int VISIBLE = 4;
  if (menuSel < menuTop)
    menuTop = menuSel;
  if (menuSel >= menuTop + VISIBLE)
    menuTop = menuSel - VISIBLE + 1;

  oled.setFont(u8g2_font_6x10_tf);
  char valBuf[10];
  for (int r = 0; r < VISIBLE && (menuTop + r) < MENU_N; r++) {
    int i = menuTop + r;
    int y = 24 + r * 10;
    if (i == menuSel) {
      oled.drawRBox(0, y - 9, 120, 11, 2);
      oled.setDrawColor(0);
    }
    oled.drawStr(4, y, menuNames[i]);
    menuValue(i, valBuf, sizeof(valBuf));
    if (valBuf[0]) {
      int w = oled.getStrWidth(valBuf);
      oled.drawStr(116 - w, y, valBuf);
    }
    oled.setDrawColor(1);
  }

  if (MENU_N > VISIBLE) {
    const int x = 124, y0 = 15, h = 36;
    oled.drawVLine(x, y0, h);
    int th = max(6, h * VISIBLE / MENU_N);
    int ty = y0 + (h - th) * menuTop / (MENU_N - VISIBLE);
    oled.drawBox(x - 1, ty, 3, th);
  }
  oled.sendBuffer();
}

void doMenuSelect() {
  switch (menuSel) {
  case MI_FOLLOW:
    runFollow();
    break;
  case MI_CALIB:
    calibrate();
    break;
  case MI_SENSOR:
    screenSensors();
    break;
  case MI_ANALOG:
    screenAnalog();
    break;
  case MI_MOTOR:
    motorTest();
    break;
  case MI_PID:
    screenPid();
    break;
  case MI_SPEED:
    screenSpeed();
    break;
  case MI_TURN:
    screenTurn();
    break;
  case MI_LINE:
    screenLineColor();
    break;
  }
}

void menu() {
  drawTopMenu();
  while (1) {
    IWatchdog.reload();
    if (btnPressed(BUTTON_UP_PIN)) {
      menuSel = (menuSel + MENU_N - 1) % MENU_N;
      drawTopMenu();
    } else if (btnPressed(BUTTON_DOWN_PIN)) {
      menuSel = (menuSel + 1) % MENU_N;
      drawTopMenu();
    } else if (btnPressed(BUTTON_SELECT_PIN)) {
      doMenuSelect();
      drawTopMenu();
    } else if (btnPressed(BUTTON_BACK_PIN)) {
      saveIfDirty();
      drawTopMenu();
    }
  }
}

// ============================================================================
// SETUP / LOOP
// ============================================================================
void setup() {
  pinMode(left_motor_IN1, OUTPUT);
  pinMode(left_motor_IN2, OUTPUT);
  pinMode(right_motor_IN1, OUTPUT);
  pinMode(right_motor_IN2, OUTPUT);
  digitalWrite(left_motor_IN1, LOW);
  digitalWrite(left_motor_IN2, LOW);
  digitalWrite(right_motor_IN1, LOW);
  digitalWrite(right_motor_IN2, LOW);

  IWatchdog.begin(WATCHDOG_TIMEOUT_US);

  analogReadResolution(12);
  analogWriteResolution(8);
  analogWriteFrequency(25000);

  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);

  pinMode(BUTTON_UP_PIN, INPUT_PULLUP);
  pinMode(BUTTON_DOWN_PIN, INPUT_PULLUP);
  pinMode(BUTTON_SELECT_PIN, INPUT_PULLUP);
  pinMode(BUTTON_BACK_PIN, INPUT_PULLUP);

  pinMode(LED, OUTPUT);
  ledOff();

  oled.begin();
  oled.setBusClock(400000);
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(10, 26, "LFR STM32F411");
  oled.drawStr(28, 42, "booting...");
  oled.sendBuffer();

  loadConfig();
  motorStop();
  delay(600);
}

void loop() { menu(); }
