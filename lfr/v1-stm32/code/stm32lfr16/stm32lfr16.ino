/*
 * STM32F411_LineFollower.ino  –  v6 (LFR3-style smooth OLED menu)
 * ------------------------------------------------------------------
 * 16-channel line follower for the STM32F411 (Blackpill).
 * SSD1306 128x64 OLED (U8g2, hardware I2C) + 4-button on-device menu.
 *
 * This is the STM32 sibling of LFR3.ino: same feature set and menu logic,
 * but WITHOUT any WiFi / Bluetooth / web dashboard / telemetry (the F411
 * Blackpill has no radio). All control is on-device via the 4 buttons and
 * the OLED. Config is saved to EEPROM (emulated in flash).
 *
 * UI restyle to match LFR3: every screen shares a rounded title bar and a
 * bottom hint bar, the current row gets a rounded highlight, the main menu
 * shows each setting's live value inline and scrolls in a window, speeds are
 * progress bars, the run screen has a live line-position tracker, and the
 * Analog tab shows the raw 12-bit ADC of all 16 channels as a numeric grid
 * (no bar graph).
 *
 * ── OLED WIRING (I2C1, default Wire) ──────────────────────────────
 *   OLED SDA -> PB7      OLED SCL -> PB6      (addr 0x3C)
 *
 * ── BUTTONS ───────────────────────────────────────────────────────
 *   UP PA5   DOWN PA4   SELECT PA3   BACK PA7
 *
 * ── MENU ───────────────────────────────────────────────────────────
 *   Follow / Calibrate / Sensor / Analog / Motor Test / PID / Speed /
 *   Line Color.  UP/DOWN navigate or adjust, SELECT enter/edit,
 *   BACK leave a tab (plays SAVE animation + writes EEPROM if changed).
 *
 * Board     : STM32F411 (STM32duino / Arduino_Core_STM32)
 * Libraries : EEPROM, IWatchdog, U8g2, Wire
 */

#include <EEPROM.h>
#include <IWatchdog.h>
#include <U8g2lib.h>
#include <Wire.h>

// ============================================================================
// OLED  (SSD1306 128x64, hardware I2C on default Wire: SDA=PB7, SCL=PB6)
// ============================================================================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);

// ============================================================================
// PINS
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
#define MUX_SETTLE_US 15
#define SLEW_STEP_PER_MS 255
#define DIR_CHANGE_DELAY_MS 2

#define MOTOR_TEST_SPEED 50 // % for motor test

// Geometry-aware lateral weights for 16-channel array (centered on 0).
const float sensorPos[sensorNumber] = {-90, -78, -66, -54, -42, -30, -18, -6,
                                      6,   18,  30,  42,  54,  66,  78,  90};

// ---- Sensor group masks (bit i = MUX channel i) ----
const uint16_t MASK_CENTER = 0b0000000110000000; // S7, S8
const uint16_t MASK_LEFT   = 0b0000000000001111; // S0..S3
const uint16_t MASK_RIGHT  = 0b1111000000000000; // S12..S15

// ---- Diamond-fix thresholds ----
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
// rightMotorReverse defaults true to correct reversed physical wiring.
bool leftMotorReverse = false;
bool rightMotorReverse = true;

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
#define CALIB_TIME_MS 7000UL // 7-second sweep (matches LFR3)

float lastError = 0;
float integral = 0;

// Set true whenever a setting is actually changed so we only write EEPROM
// (and play the SAVE animation) when there is something worth saving.
bool configDirty = false;

// ============================================================================
// EEPROM LAYOUT
// ============================================================================
#define EE_MAGIC_ADDR 0
#define EE_MAGIC 0xB7
#define EE_ACTIVE 1
#define EE_BASE 2
#define EE_ROT 3
#define EE_DARK 4
#define EE_CALVALID 5
#define EE_REF 6   // 16 bytes -> 6..21
#define EE_PID 22  // 5 x 6 bytes -> 22..51
#define EE_LREV 52 // left  motor reverse flag
#define EE_RREV 53 // right motor reverse flag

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
// 'reverse' flips which pin gets the PWM, correcting physical wiring
// without touching the PID-computed sign of the command.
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
    lCoastT = millis();
  if (lDir != 0 && lastLDir == 0 && millis() - lCoastT < DIR_CHANGE_DELAY_MS) {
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
    rCoastT = millis();
  if (rDir != 0 && lastRDir == 0 && millis() - rCoastT < DIR_CHANGE_DELAY_MS) {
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

float getLineError() {
  float sum = 0;
  int cnt = 0;
  for (int i = 0; i < sensorNumber; i++)
    if (sensorOn[i]) {
      sum += sensorPos[i];
      cnt++;
    }
  if (cnt == 0)
    return lastError;
  return sum / cnt;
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
// OLED UI HELPERS  (LFR3 smooth style, translated to U8g2)
// Every screen shares a rounded title bar and a bottom hint bar.
// ============================================================================
// Rounded title bar with black text on white. Optional right-aligned info.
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

// Thin separator + button hint along the bottom edge.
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

// Only save + animate if a setting was actually changed.
void saveIfDirty() {
  if (configDirty) {
    saveAnim();
    configDirty = false;
  }
}

// ============================================================================
// CALIBRATION  (7-second sweep, matches LFR3)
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
    // progress + live bars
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
  // during the sweep. Outer feelers often never cross the line, so we
  // require ENOUGH good channels, not all. Weak channels inherit a safe
  // threshold derived from the good ones so they don't false-trigger.
  int goodCount = 0;
  long sumGoodRef = 0;
  for (int i = 0; i < sensorNumber; i++) {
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
  oled.drawStr(2, 30, calibrationValid ? "Calibration OK" : "WEAK signal!");
  oled.drawStr(2, 44, l1);
  oled.sendBuffer();
  delay(1200);

  saveAnim();          // calibrate always produces a new result -> always save
  configDirty = false; // just saved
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
    oled.clearBuffer();
    uiHeader("SENSORS", sumOnSensor ? "LINE" : "--");
    drawSensorBar(16, 26);
    oled.drawVLine(64, 15, 28); // center guide
    oled.setFont(u8g2_font_5x7_tf);
    char buf[10];
    dtostrf(getLineError(), 0, 1, buf);
    char line[28];
    snprintf(line, sizeof(line), "on:%d  err:%s", sumOnSensor, buf);
    oled.drawStr(2, 50, line);
    uiFooter("BACK = exit");
    oled.sendBuffer();

    if (btnPressed(BUTTON_BACK_PIN))
      return; // view-only
  }
}

// ============================================================================
// ANALOG VIEW — raw 12-bit ADC of all 16 channels as a 4x4 numeric grid.
// No bar graph, no per-channel picker — just the numbers (matches LFR3).
// Channel = row*4 + col, i.e. reading order 0..15.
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
// SPEED EDITOR  (progress bars, LFR3 style)
// ============================================================================
void screenSpeed() {
  int field = 0; // 0 follow, 1 rotate
  bool editing = false;
  const char *lbl[2] = {"Follow", "Rotate"};

  while (1) {
    IWatchdog.reload();
    oled.clearBuffer();
    uiHeader("SPEED", "");
    oled.setFont(u8g2_font_6x10_tf);
    int v[2] = {baseSpeed, rotSpeed};
    for (int i = 0; i < 2; i++) {
      int y = 26 + i * 18;
      if (i == field) {
        if (editing)
          oled.drawRFrame(1, y - 11, 126, 20, 3);
        else
          oled.drawBox(0, y - 10, 2, 18);
      }
      oled.drawStr(5, y, lbl[i]);
      char b[6];
      snprintf(b, 6, "%d%%", v[i]);
      int w = oled.getStrWidth(b);
      oled.drawStr(120 - w, y, b);
      // progress bar
      int by = y + 3;
      oled.drawFrame(4, by, 120, 6);
      int pw = 118 * v[i] / 100;
      if (pw > 0)
        oled.drawBox(5, by + 1, max(2, pw), 4);
    }
    uiFooter(editing ? "SEL ok  U/D +/-" : "SEL edit  BK save");
    oled.sendBuffer();

    if (btnPressed(BUTTON_SELECT_PIN)) {
      editing = !editing;
    } else if (btnPressed(BUTTON_UP_PIN)) {
      if (!editing)
        field ^= 1;
      else if (field == 0) {
        baseSpeed = min(100, baseSpeed + 5);
        configDirty = true;
      } else {
        rotSpeed = min(100, rotSpeed + 5);
        configDirty = true;
      }
    } else if (btnPressed(BUTTON_DOWN_PIN)) {
      if (!editing)
        field ^= 1;
      else if (field == 0) {
        baseSpeed = max(0, baseSpeed - 5);
        configDirty = true;
      } else {
        rotSpeed = max(0, rotSpeed - 5);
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
// LINE FOLLOWING  (diamond-safe) — with live LFR3-style run screen
// ============================================================================
static void drawRunScreen(float err) {
  oled.clearBuffer();
  char info[6];
  snprintf(info, sizeof(info), "P%d", activePid + 1);
  uiHeader("RUN", info);

  // Live 16-cell sensor bar
  drawSensorBar(16, 9);

  // Line-position tracker: a track with a marker driven by the error.
  int y = 34;
  oled.drawHLine(4, y, 120);
  oled.drawVLine(64, y - 2, 5); // center tick
  int mx = 64 + constrain((int)(err * 60 / 95), -60, 60);
  oled.drawDisc(mx, y, 3);

  // Stats row
  oled.setFont(u8g2_font_5x7_tf);
  char line[28];
  snprintf(line, sizeof(line), "on:%d %s%s%s", sumOnSensor,
           lineIsDark ? "BLK" : "WHT", nodeLeft() ? " JL" : "",
           nodeRight() ? " JR" : "");
  oled.drawStr(2, 50, line);
  uiFooter("BACK = STOP");
  oled.sendBuffer();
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

  integral = 0;
  lastError = 0;
  float dFiltered = 0;
  float lastStrongError = 0;

  unsigned long lostSince = 0;
  unsigned long flipSince = 0;
  unsigned long lastDraw = 0;
  int8_t recoverDir = 0;
  bool flipped = false;

  PidProfile p = pidProf[activePid];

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

    // ---- Junction straight-through ---------------------------------
    // Wide coverage OR a mask-detected left/right node = go straight.
    if (sumOnSensor >= JUNCTION_THRESHOLD || nodeLeft() || nodeRight()) {
      integral = 0;
      dFiltered = 0;
      lastError = 0;
      motor(pct2pwm(baseSpeed), pct2pwm(baseSpeed));
    } else {
      if (sumOnSensor >= RECOVER_MIN_SENSORS && fabsf(error) > RECOVER_MIN_ERR)
        lastStrongError = error;

      integral = constrain(integral + error, -I_MAX, I_MAX);
      dFiltered = D_FILTER_ALPHA * (error - lastError) +
                  (1.0f - D_FILTER_ALPHA) * dFiltered;
      lastError = error;
      float out = p.kp * error + p.ki * integral + p.kd * dFiltered;

      int base = pct2pwm(baseSpeed) - (int)(fabs(error) * CURVE_SLOWDOWN_GAIN);
      int floorP = pct2pwm(min((int)baseSpeed, MIN_CURVE_PCT));
      if (base < floorP)
        base = floorP;

      motor(constrain(base + (int)out, -255, 255),
            constrain(base - (int)out, -255, 255));
    }

    // ---- Throttled OLED refresh (keep PID loop fast) ---------------
    if (millis() - lastDraw > 200) {
      lastDraw = millis();
      drawRunScreen(error);
    }
  }
}

// ============================================================================
// MENU  (LFR3-style scrolling list with inline live values + scrollbar)
// ============================================================================
enum MenuId {
  MI_FOLLOW = 0,
  MI_CALIB,
  MI_SENSOR,
  MI_ANALOG,
  MI_MOTOR,
  MI_PID,
  MI_SPEED,
  MI_LINE,
  MENU_N
};
const char *menuNames[MENU_N] = {"Follow", "Calibrate",  "Sensor",
                                 "Analog", "Motor Test", "PID",
                                 "Speed",  "Line Color"};

int menuSel = 0;
int menuTop = 0;

// Inline value string for the relevant rows (LFR3 style).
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

  // Slim scrollbar on the far right.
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
