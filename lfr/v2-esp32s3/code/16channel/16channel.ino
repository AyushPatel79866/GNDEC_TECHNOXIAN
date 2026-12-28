/*
 * IDLineBot_Recreation.ino
 * ------------------------------------------------------------------
 * From-scratch re-creation of the "IDLineBot" feature set observed in
 * the compiled firmware (IDLineBot.ino.bin / v1.3.4.bin):
 *
 *   - 14-channel MUX IR line sensor (CD74HC4067 style),
 *     C-shaped array with the ends curved inward/forward
 *   - Dual A4950 motor drivers (LEDC PWM) + PID line following
 *   - 5 selectable PID profiles, editable live from the dashboard
 *   - Black / white line support + auto-detect at boot (CALIB)
 *   - PLAN editor: "follow line, after N junctions do ACTION
 *     at SPEED % using PID x" (STRAIGHT / TURN L / TURN R / U-TURN /
 *     STOP / FAN ON / FAN OFF / PICK / PLACE)
 *   - WiFi SoftAP + WebSocket web dashboard (live 14-sensor view,
 *     sliders, RC drive pad, fan + pick/place servo)
 *   - SSD1306 OLED status display + 4-button on-device menu
 *     (BTN1 START, BTN2 next menu item, BTN3 change value, BTN4 STOP)
 *   - Config and plans saved to flash (Preferences / NVS)
 *
 * NOTE: This is NOT the original IDLineBot source code. Compiled .bin
 * files cannot be decompiled back to source. This is an independent
 * implementation of the same feature set.
 *
 * Board   : ESP32-S3 Dev Module
 * Libraries (install first):
 *   - ESPAsyncWebServer + AsyncTCP
 *   - ESP32Servo
 *   - Adafruit SSD1306 + Adafruit GFX (OLED)
 *
 * Usage: power on -> join WiFi "IDLineBot" (pass: 12345678)
 *        -> open http://192.168.4.1 in a phone browser.
 */

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <AsyncTCP.h>
#include <ESP32Servo.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
// SparkFun_TB6612.h removed — A4950 is driven directly via LEDC PWM

// ================= WIFI AP =================
const char *AP_SSID = "causmic2";
const char *AP_PASS = "12345678";

// ================= PINS ====================
// ---- ESP32-S3 wiring ----
const int s0Pin = 10, s1Pin = 11, s2Pin = 12, s3Pin = 13; // MUX S0..S3
const int analogZPin = 1; // MUX SIG/COM (ADC1). MUX EN is tied to GND.

// Buttons drive a full phone-free OLED menu:
//   BTN1 = UP | BTN2 = DOWN | BTN3 = SELECT/EDIT | BTN4 = BACK/STOP
#define BTN_START 16 // Button 1: UP  (move selection up / increase value)
#define BTN_MENU 15  // Button 2: DOWN (move selection down / decrease value)
#define BTN_SET 17   // Button 3: SELECT / toggle EDIT
#define BTN_STOP 18  // Button 4: BACK (exit screen) / STOP during a run

// A4950: IN1/IN2 per motor, both PWM-capable. No PWM or STBY pins.
#define L_IN1 4 // A4950 AIN1 (left motor)
#define L_IN2 5 // A4950 AIN2 (left motor)
#define R_IN1 6 // A4950 BIN1 (right motor)
#define R_IN2 7 // A4950 BIN2 (right motor)

// OLED: SSD1306 128x64 I2C — bus shared with future MPU-6500
#define I2C_SDA 8
#define I2C_SCL 9
#define OLED_ADDR 0x3C

// Optional peripherals — not in the current wiring, pins are free on S3
#define FAN_PIN 14
#define SERVO_PIN 21

// ================= A4950 DRIVER ============
const int PWM_FREQ = 20000; // 20 kHz -> silent, above audible range
const int PWM_RES = 8;      // 8-bit: 0..255, matches pct2pwm()

class A4950 {
public:
  A4950(int in1, int in2, int dir = 1) : _in1(in1), _in2(in2), _dir(dir) {}

  void begin() {
    ledcAttach(_in1, PWM_FREQ, PWM_RES); // ESP32 Arduino core 3.x
    ledcAttach(_in2, PWM_FREQ,
               PWM_RES); // (core 2.x: ledcSetup + ledcAttachPin)
    brake();
  }

  // speed: -255..255 — same interface as the TB6612 library's drive().
  // Slow-decay (brake) PWM: hold one input HIGH, PWM the other inverted.
  // Gives a more linear speed response than fast decay — better for PID.
  void drive(int speed) {
    speed = constrain(speed, -255, 255) * _dir;
    if (speed >= 0) {
      ledcWrite(_in1, 255);
      ledcWrite(_in2, 255 - speed);
    } else {
      ledcWrite(_in2, 255);
      ledcWrite(_in1, 255 + speed);
    }
  }

  void brake() {
    ledcWrite(_in1, 255);
    ledcWrite(_in2, 255);
  } // short brake
  void coast() {
    ledcWrite(_in1, 0);
    ledcWrite(_in2, 0);
  } // freewheel

  // Live polarity control (used by the on-device Motor Test screen).
  void setDir(int d) { _dir = (d < 0) ? -1 : 1; }
  int getDir() const { return _dir; }

private:
  int _in1, _in2, _dir;
};

A4950 motorL(L_IN1, L_IN2, 1); // LEFT  (flip dir to -1 if reversed)
A4950 motorR(R_IN1, R_IN2, 1); // RIGHT
Servo arm;

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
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

uint8_t activePid = 2;  // 0..4
uint8_t baseSpeed = 70; // % default follow speed
uint8_t rotSpeed = 85;  // % rotation speed for turns
uint8_t driveSpd1 = 55; // % RC drive speed
uint8_t driveSpd2 = 85; // % RC fast drive speed
uint8_t accelStep = 10; // % speed ramp step (reserved)
int threshold = 45;     // raw ADC threshold
bool lineIsDark = true;
int8_t motorLdir = 1; // left motor polarity: 1 = normal, -1 = reversed
int8_t motorRdir = 1; // right motor polarity: 1 = normal, -1 = reversed
bool wifiOn = true;   // WiFi SoftAP + dashboard (Settings can fully disable it)
void applyWifi(bool on); // fwd decl: used by the menu before its definition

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
  uint8_t action;    // action code above
  uint8_t speed;     // % follow speed for this step
  uint8_t pid;       // PID profile 0..4
  uint8_t color;     // 0 = black line, 1 = white line
};

#define MAX_STEPS 12
PlanStep plan[MAX_STEPS];
uint8_t planCount = 0;

// ================= RUNTIME =================
enum Mode : uint8_t { M_IDLE = 0, M_RUN = 1, M_RC = 2 };
volatile Mode mode = M_IDLE;

#define NUM_SENSORS 16 // 16-ch array on MUX channels 0..15
int sensorBits[NUM_SENSORS];
uint16_t sensorMask = 0;
float error = 0, lastError = 0, integral = 0;
const float I_MAX = 200;

// ---- Per-sensor calibration ----
int sensorMin[NUM_SENSORS]; // ADC when sensor is OFF the line (background)
int sensorMax[NUM_SENSORS]; // ADC when sensor is ON the line
int sensorThr[NUM_SENSORS]; // per-sensor threshold = (min+max)/2
bool calibrated = false;

// Lateral position weight per sensor, left -> right, used to compute the
// line error. Symmetric about center (between index 7 and 8) for 16 sensors.
const float sensorPos[NUM_SENSORS] = {-90, -78, -66, -54, -42, -30, -18, -6,
                                      6,   18,  30,  42,  54,  66,  78,  90};

uint8_t currentStep = 0;
uint8_t junctionsSeen = 0;
bool onJunction = false;
unsigned long lastJunctionTime = 0;
const unsigned long JUNCTION_COOLDOWN = 400; // ms between junction triggers
unsigned long lineLostTime = 0;              // for line-lost timeout

int rcL = 0, rcR = 0; // RC motor targets
bool fanOn = false;

Preferences prefs;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

unsigned long lastTelemetry = 0;
unsigned long lastOled = 0;
unsigned long lastDebounce = 0;
// Edge-detect state for the 4 buttons (used as UP/DOWN/SELECT/BACK).
int lastUpState = HIGH, lastDownState = HIGH, lastSelState = HIGH,
    lastBackState = HIGH;

// ---- Phone-free OLED menu ----
// Buttons: BTN_START = UP | BTN_MENU = DOWN | BTN_SET = SELECT/EDIT | BTN_STOP
// = BACK/STOP
enum UiState : uint8_t {
  S_MENU = 0,
  S_PID,
  S_SPEED,
  S_SENSORS,
  S_ANALOG,
  S_MOTOR,
  S_SETTINGS
};
uint8_t uiState = S_MENU;

const char *MENU_ITEMS[] = {"Start",    "Calibrate", "PID",    "Speed",
                            "Line",     "Sensors",   "Analog", "Motors",
                            "Settings", "Save"};
const int MENU_N = 10;
int menuSel = 0;
int menuTop = 0; // first visible row (scroll offset) for the menu list

int pidField = 0;
bool pidEditing = false; // PID editor: 0=profile 1=Kp 2=Ki 3=Kd
int spdField = 0;
bool spdEditing = false; // Speed editor: 0=follow 1=rotate

// ---- Motor test + raw analog view state ----
int motorField = 0;                // 0=Left run 1=Right run 2=L pol 3=R pol
bool testL = false, testR = false; // motor-test run flags
const uint8_t testSpeed = 50;      // % speed used while testing a motor
int analogRaw[16] = {0}; // raw 12-bit ADC for all 16 MUX channels (diagnostic)

// ---- Settings screen state ----
int setField = 0;        // 0 = Telemetry toggle, 1 = B/W threshold
bool setEditing = false; // editing the numeric threshold field

unsigned long menuFlash = 0; // short "done/OK" feedback timer
const int debounceDelay = 40;

// ================= LOW LEVEL ===============
int pct2pwm(uint8_t p) { return (int)p * 255 / 100; }

void motorStop() {
  motorL.drive(0);
  motorR.drive(0);
}

void selectChannel(int ch) {
  digitalWrite(s0Pin, ch & 1);
  digitalWrite(s1Pin, ch & 2);
  digitalWrite(s2Pin, ch & 4);
  digitalWrite(s3Pin, ch & 8);
}

int readFiltered() {
  analogRead(analogZPin); // discard: flush ADC S/H after the MUX channel
                          // switch so channels don't bleed into each other
  int a = analogRead(analogZPin);
  int b = analogRead(analogZPin);
  int c = analogRead(analogZPin);
  return max(min(a, b), min(max(a, b), c)); // median of 3
}

void readSensors(bool dark) {
  sensorMask = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    selectChannel(i);
    delayMicroseconds(10); // longer settling for MUX + ADC
    int adc = readFiltered();
    if (calibrated) {
      // Use per-sensor threshold from calibration
      sensorBits[i] = dark ? (adc > sensorThr[i]) : (adc < sensorThr[i]);
    } else {
      // Fallback to global threshold (uncalibrated)
      sensorBits[i] = dark ? (adc > threshold) : (adc < threshold);
    }
    if (sensorBits[i])
      sensorMask |= (1 << i);
  }
}

// Read raw ADC values for all sensors (used during calibration)
void readSensorsRaw(int *out) {
  for (int i = 0; i < NUM_SENSORS; i++) {
    selectChannel(i);
    delayMicroseconds(10);
    out[i] = readFiltered();
  }
}

// Read raw 12-bit ADC for all 16 MUX channels (used by the Analog diagnostic
// screen). Reads every channel the MUX exposes, not just the 14 the line
// follower uses, so you can see whatever is wired to the sensor board.
void readAllChannels() {
  for (int i = 0; i < 16; i++) {
    selectChannel(i);
    delayMicroseconds(10);
    analogRaw[i] = readFiltered();
  }
}

// ----------- CALIBRATION: timed sweep -----------
// Hold CALIB → move the robot over the line by hand for ~3 seconds.
// The routine captures min/max per sensor, computes thresholds, and
// auto-detects dark vs light line.
void calibrateSensors() {
  // Initialize min/max to opposite extremes
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }

  // Show the calibration prompt (matches the new rounded-header UI style)
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.fillRoundRect(0, 0, 128, 13, 3, SSD1306_WHITE);
    oled.setTextColor(SSD1306_BLACK);
    oled.setCursor(5, 3);
    oled.print("CALIBRATE");
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(6, 22);
    oled.print("Sweep robot across");
    oled.setCursor(6, 33);
    oled.print("the line (7s)...");
    oled.drawRoundRect(4, 50, 120, 9, 2, SSD1306_WHITE); // progress track
    oled.display();
  }

  Serial.println("CALIBRATION: Sweep robot over line for 7 seconds...");

  // Capture min/max over 7 seconds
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

    // Progress bar on OLED
    if (oledOk) {
      int pct = (millis() - startMs) * 100 / CALIB_TIME;
      oled.fillRect(4, 56, pct * 120 / 100, 6, SSD1306_WHITE);
      oled.display();
    }
    delay(5); // ~200 samples/sec per sensor
  }

  // Compute per-sensor thresholds as the midpoint of each sensor's min/max.
  // A sensor is "good" only if it saw a clear swing between the line and the
  // background during the sweep. Sensors that didn't (weak/uncovered) inherit
  // the average threshold of the good ones so they don't false-trigger on
  // noise near their own flat baseline.
  const int MIN_RANGE = 150; // minimum ADC swing to trust a sensor
  bool good[NUM_SENSORS];
  int goodCount = 0;
  long sumGoodThr = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    int range = sensorMax[i] - sensorMin[i];
    good[i] = (range >= MIN_RANGE);
    if (good[i]) {
      sensorThr[i] = (sensorMin[i] + sensorMax[i]) / 2;
      sumGoodThr += sensorThr[i];
      goodCount++;
    }
  }
  int fallbackThr = goodCount ? (int)(sumGoodThr / goodCount) : 2048;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!good[i])
      sensorThr[i] = fallbackThr; // safe average for sensors that missed
    Serial.printf("  S%02d: min=%4d max=%4d thr=%4d %s\n", i, sensorMin[i],
                  sensorMax[i], sensorThr[i], good[i] ? "OK" : "weak");
  }

  // Global threshold (fallback / display). Trust the calibration only if a
  // few sensors saw the line.
  //
  // NOTE: We intentionally DO NOT auto-detect the line color here. The old
  // heuristic re-read the sensors after the sweep (when the robot usually
  // isn't centered on the line) and kept flipping lineIsDark to WHITE. The
  // color is chosen by the user from the Line menu and left untouched.
  threshold = fallbackThr;
  calibrated = (goodCount >= 3);

  Serial.printf(
      "CALIBRATION DONE: lineIsDark=%d, avgThreshold=%d, goodSensors=%d, "
      "calibrated=%d\n",
      lineIsDark, threshold, goodCount, calibrated);

  // Show results on OLED (matches the new rounded-header UI style)
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.fillRoundRect(0, 0, 128, 13, 3, SSD1306_WHITE);
    oled.setTextColor(SSD1306_BLACK);
    oled.setCursor(5, 3);
    oled.print("CALIB DONE");
    oled.setCursor(123 - (int)strlen(lineIsDark ? "BLK" : "WHT") * 6, 3);
    oled.print(lineIsDark ? "BLK" : "WHT");
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(4, 16);
    oled.print(calibrated ? "Status: OK" : "Status: WEAK");
    oled.setCursor(4, 26);
    oled.print("Thr avg: ");
    oled.print(threshold);
    // Per-sensor threshold bars along the bottom
    for (int i = 0; i < NUM_SENSORS; i++) {
      int h = map(sensorThr[i], 0, 4095, 2, 22);
      int x = i * 8; // 16 bars * 8px = 128px wide
      oled.drawRoundRect(x, 62 - 22, 7, 22, 1, SSD1306_WHITE);
      oled.fillRoundRect(x, 62 - h, 7, h, 1, SSD1306_WHITE);
    }
    oled.display();
    delay(1500); // show results briefly
  }
}

// Legacy wrapper for compatibility with menu system
void detectLineColor() { calibrateSensors(); }

float getLineError() {
  float sum = 0;
  int cnt = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (sensorBits[i]) {
      sum += sensorPos[i]; // use geometry-aware weights
      cnt++;
    }
  }
  if (!cnt)
    return lastError; // hold last known direction
  return sum / cnt;
}

// C-shaped array: outer sensors curve inward/forward.
// Junction detection requires center sensors to also be on the line,
// preventing false triggers when the robot is just on a curve.
bool centerOnLine() { return sensorBits[7] || sensorBits[8]; }
bool lineLost() { return sensorMask == 0; }
bool nodeLeft() {
  return sensorBits[0] && sensorBits[1] && sensorBits[2] && sensorBits[3] &&
         centerOnLine();
}
bool nodeRight() {
  return sensorBits[12] && sensorBits[13] && sensorBits[14] && sensorBits[15] &&
         centerOnLine();
}

// ================= MOTION ==================
void followPid(uint8_t spdPct, uint8_t pidIdx) {
  error = getLineError();
  integral = constrain(integral + error, -I_MAX, I_MAX);
  PidProfile &p = pidProf[pidIdx];
  float out = p.kp * error + p.ki * integral + p.kd * (error - lastError);
  lastError = error;
  int base = pct2pwm(spdPct);
  motorL.drive(constrain(base + (int)out, -255, 255));
  motorR.drive(constrain(base - (int)out, -255, 255));
}

// dir: +1 = rotate right, -1 = rotate left. Stops when center sensors
// re-acquire the line (same "turn until line found" trick as before).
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
    mode = M_IDLE;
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
  mode = M_RUN;
}

void stopAll() {
  mode = M_IDLE;
  rcL = rcR = 0;
  motorStop();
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

  // ---- junction counting (with cooldown to prevent double-triggers) ----
  bool junc = nodeLeft() || nodeRight();
  if (junc && !onJunction &&
      (millis() - lastJunctionTime > JUNCTION_COOLDOWN)) {
    onJunction = true;
    lastJunctionTime = millis();
    junctionsSeen++;
    if (usePlan && junctionsSeen >= st.junctions) {
      executeAction(st, dark);
      junctionsSeen = 0;
      onJunction = false;
      currentStep++; // next plan step (falls back to defaults after last)
      return;
    }
  }
  if (!junc)
    onJunction = false;

  // ---- lost line recovery: spin toward last known side (half speed + timeout)
  // ----
  if (lineLost()) {
    if (lineLostTime == 0)
      lineLostTime = millis();            // start timeout
    if (millis() - lineLostTime > 2000) { // give up after 2s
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
  lineLostTime = 0; // reset timeout when line is found

  followPid(st.speed, st.pid);
}

// ================= MENU ACTIONS ============
// Picking an item on the top-level list.
void doMenuSelect() {
  switch (menuSel) {
  case 0:
    startRun();
    break; // Start -> line follow
  case 1:
    calibrateSensors();
    break; // Calibrate (blocking sweep)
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
    break; // Line color
  case 5:
    uiState = S_SENSORS;
    break; // live digital sensor view
  case 6:
    readAllChannels(); // prime values so the screen isn't blank on entry
    uiState = S_ANALOG;
    break; // raw analog sensor view
  case 7:
    motorField = 0;
    testL = testR = false;
    uiState = S_MOTOR;
    break; // motor test
  case 8:
    uiState = S_SETTINGS;
    break; // settings (telemetry toggle)
  case 9:
    saveConfig();
    menuFlash = millis();
    break; // Save to flash
  }
  ws.textAll(cfgJson()); // keep the web dashboard in sync (optional)
}

// ---- UP / DOWN / SELECT / BACK dispatch by UI state ----
void uiUp() {
  if (mode == M_RUN)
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
      spdField ^= 1;
    else if (spdField == 0)
      baseSpeed = min(100, baseSpeed + 5);
    else
      rotSpeed = min(100, rotSpeed + 5);
    break;
  case S_MOTOR:
    motorField = (motorField + 3) % 4;
    break;
  case S_SETTINGS:
    if (setEditing)
      threshold = min(4095, threshold + 25); // raise B/W cutoff
    else
      setField ^= 1;
    break;
  default:
    break;
  }
}

void uiDown() {
  if (mode == M_RUN)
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
      spdField ^= 1;
    else if (spdField == 0)
      baseSpeed = max(0, baseSpeed - 5);
    else
      rotSpeed = max(0, rotSpeed - 5);
    break;
  case S_MOTOR:
    motorField = (motorField + 1) % 4;
    break;
  case S_SETTINGS:
    if (setEditing)
      threshold = max(0, threshold - 25); // lower B/W cutoff
    else
      setField ^= 1;
    break;
  default:
    break;
  }
}

void uiSelect() {
  if (mode == M_RUN)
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
    if (setField == 0) {
      wifiOn = !wifiOn; // enable / fully disable WiFi (SoftAP)
      applyWifi(wifiOn);
    } else {
      setEditing = !setEditing; // edit B/W threshold
    }
    break;
  case S_MOTOR:
    switch (motorField) {
    case 0:
      testL = !testL;
      break; // toggle left motor forward
    case 1:
      testR = !testR;
      break; // toggle right motor forward
    case 2:
      motorLdir = -motorLdir;
      motorL.setDir(motorLdir);
      break; // flip left polarity (takes effect immediately)
    case 3:
      motorRdir = -motorRdir;
      motorR.setDir(motorRdir);
      break; // flip right polarity
    }
    break;
  default:
    break;
  }
}

void uiBack() {
  if (mode == M_RUN) {
    stopAll();
    uiState = S_MENU;
    return;
  } // BTN4 = STOP during a run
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
    break;
  case S_SETTINGS:
    saveConfig(); // persist telemetry setting
    uiState = S_MENU;
    break;
  case S_MOTOR:
    testL = testR = false;
    motorStop();
    saveConfig(); // persist any polarity changes
    uiState = S_MENU;
    break;
  default:
    break; // already at top menu
  }
}

// ================= BUTTONS =================
// BTN_START=UP  BTN_MENU=DOWN  BTN_SET=SELECT/EDIT  BTN_STOP=BACK/STOP
void updateButtons() {
  if (millis() - lastDebounce < debounceDelay)
    return;
  int u = digitalRead(BTN_START);
  int d = digitalRead(BTN_MENU);
  int s = digitalRead(BTN_SET);
  int b = digitalRead(BTN_STOP);
  bool acted = false;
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

// ================= OLED UI (phone-free menu, 128x64) ==========
// A cleaner, more consistent look: every screen shares a rounded title
// bar and a bottom hint bar, the current row gets a rounded highlight,
// the main menu shows each setting's live value inline and scrolls in a
// 4-row window, speeds are shown as progress bars, and the run screen
// has a live "line position" tracker driven by the PID error. This makes
// the whole UI feel like one smooth, simple system instead of five
// unrelated screens.

static int uiTextW(const char *s) { return (int)strlen(s) * 6; } // 6px/char

// Rounded title bar. `title` sits on the left, optional `info` on the right.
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

// Thin separator + button hint along the bottom edge.
void drawFooter(const char *hint) {
  oled.drawFastHLine(0, 53, 128, SSD1306_WHITE);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(3, 56);
  oled.print(hint);
}

// Slim vertical scrollbar on the far right for windowed lists.
void drawScrollbar(int top, int visible, int total) {
  if (total <= visible)
    return;
  const int x = 125, y0 = 15, h = 46;
  oled.drawFastVLine(x + 1, y0, h, SSD1306_WHITE);
  int th = max(6, h * visible / total);
  int ty = y0 + (h - th) * top / (total - visible);
  oled.fillRoundRect(x, ty, 3, th, 1, SSD1306_WHITE);
}

void drawRunScreen() {
  char info[8];
  snprintf(info, sizeof(info), "P%d", activePid + 1);
  drawHeader("RUN", info);

  // Live 16-cell sensor bar (16 * 8px = 128px wide)
  for (int i = 0; i < NUM_SENSORS; i++) {
    int x = i * 8;
    if (sensorBits[i])
      oled.fillRoundRect(x, 16, 7, 9, 1, SSD1306_WHITE);
    else
      oled.drawRoundRect(x, 16, 7, 9, 1, SSD1306_WHITE);
  }

  // Line-position tracker: a track with a marker driven by the PID error.
  int y = 32;
  oled.drawFastHLine(4, y, 120, SSD1306_WHITE);
  oled.drawFastVLine(64, y - 2, 5, SSD1306_WHITE); // center tick
  int mx = 64 + constrain((int)(error * 60 / 85), -60, 60);
  oled.fillCircle(mx, y, 3, SSD1306_WHITE);

  // Stats row
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(2, 41);
  oled.print("S");
  oled.print(currentStep + 1);
  oled.print("  J");
  oled.print(junctionsSeen);
  oled.print("  ");
  oled.print(lineIsDark ? "BLK" : "WHT");
  if (fanOn)
    oled.print("  FAN");

  drawFooter("BTN4 = STOP");
}

void drawMenuScreen() {
  char info[8];
  snprintf(info, sizeof(info), "P%d", activePid + 1);
  drawHeader("MENU", info);

  const int VISIBLE = 4;
  // Keep the selection inside the visible window (smooth auto-scroll).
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

    // Inline live value shown on the right of the relevant rows.
    valBuf[0] = 0;
    switch (i) {
    case 1:
      strcpy(valBuf, calibrated ? "OK" : "--");
      break; // Calibrate
    case 2:
      snprintf(valBuf, sizeof(valBuf), "P%d", activePid + 1);
      break; // PID
    case 3:
      snprintf(valBuf, sizeof(valBuf), "%d%%", baseSpeed);
      break; // Speed
    case 4:
      strcpy(valBuf, lineIsDark ? "BLK" : "WHT");
      break; // Line
    case 7:
      snprintf(valBuf, sizeof(valBuf), "%c/%c", motorLdir > 0 ? 'N' : 'R',
               motorRdir > 0 ? 'N' : 'R');
      break; // Motors (L/R polarity)
    case 8:
      strcpy(valBuf, wifiOn ? "ON" : "OFF");
      break; // Settings (WiFi)
    }
    if (valBuf[0]) {
      oled.setCursor(118 - uiTextW(valBuf), y + 1);
      oled.print(valBuf);
    }
    oled.setTextColor(SSD1306_WHITE);
  }
  drawScrollbar(menuTop, VISIBLE, MENU_N);

  // Brief "SAVED" toast over the header.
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
  const char *lbl[2] = {"Follow", "Rotate"};
  int v[2] = {baseSpeed, rotSpeed};
  for (int i = 0; i < 2; i++) {
    int y = 17 + i * 18;
    // Selection marker: full outline while editing, side bar otherwise.
    if (i == spdField) {
      if (spdEditing)
        oled.drawRoundRect(1, y - 3, 126, 20, 3, SSD1306_WHITE);
      else
        oled.fillRect(0, y - 2, 2, 18, SSD1306_WHITE);
    }
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(5, y);
    oled.print(lbl[i]);
    char num[6];
    snprintf(num, sizeof(num), "%d%%", v[i]);
    oled.setCursor(120 - uiTextW(num), y);
    oled.print(num);
    // Progress bar
    int by = y + 10;
    oled.drawRoundRect(4, by, 120, 7, 2, SSD1306_WHITE);
    int w = 118 * v[i] / 100;
    if (w > 0)
      oled.fillRoundRect(5, by + 1, max(2, w), 5, 1, SSD1306_WHITE);
  }
  drawFooter(spdEditing ? "SEL ok  U/D +/-" : "SEL edit  BK back");
}

void drawSensorScreen() {
  drawHeader("SENSORS", sensorMask ? "LINE" : "--");
  for (int i = 0; i < NUM_SENSORS; i++) {
    int x = i * 8; // 16 * 8px = 128px wide
    if (sensorBits[i])
      oled.fillRoundRect(x, 16, 7, 26, 1, SSD1306_WHITE);
    else
      oled.drawRoundRect(x, 16, 7, 26, 1, SSD1306_WHITE);
  }
  oled.drawFastVLine(64, 15, 28, SSD1306_WHITE); // center guide
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(4, 45);
  oled.print("err ");
  oled.print(getLineError(), 0);
  drawFooter("BTN4 = BACK");
}

// Raw 12-bit ADC values for all 16 MUX channels, laid out as a 4x4 numeric
// grid (channel = row*4 + col, i.e. reading order 0..15). No bar graph — just
// the numbers, so you can watch every channel respond in real time.
void drawAnalogScreen() {
  drawHeader("ANALOG", "ch0-15");
  oled.setTextColor(SSD1306_WHITE);
  for (int i = 0; i < 16; i++) {
    int col = i % 4;
    int row = i / 4;
    int cx = col * 32; // 4 columns, 32px each
    int y = 17 + row * 9;
    char buf[6];
    snprintf(buf, sizeof(buf), "%4d", analogRaw[i]);
    // Right-align the value inside its column for a tidy table look.
    oled.setCursor(cx + 30 - uiTextW(buf), y);
    oled.print(buf);
  }
  drawFooter("row-major  BK back");
}

// Motor test: run either motor forward and flip its polarity if reversed.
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

// Settings: WiFi turns the SoftAP + dashboard fully on/off (off = no hotspot
// at all); Threshold is the raw ADC cutoff that separates a black line from a
// white one (uncalibrated: dark line = ADC above it, white line = below it).
void drawSettingsScreen() {
  drawHeader("SETTINGS", "");
  const char *lbl[2] = {"WiFi", "Threshold"};
  char val[2][8];
  strcpy(val[0], wifiOn ? "ON" : "OFF");
  snprintf(val[1], sizeof(val[1]), "%d", threshold);
  for (int i = 0; i < 2; i++) {
    int y = 18 + i * 14;
    if (i == setField) {
      if (setEditing && i == 1) { // numeric field being edited = solid
        oled.fillRoundRect(0, y - 3, 128, 13, 2, SSD1306_WHITE);
        oled.setTextColor(SSD1306_BLACK);
      } else {
        oled.drawRoundRect(0, y - 3, 128, 13, 2, SSD1306_WHITE);
        oled.setTextColor(SSD1306_WHITE);
      }
    } else {
      oled.setTextColor(SSD1306_WHITE);
    }
    oled.setCursor(5, y);
    oled.print(lbl[i]);
    oled.setCursor(120 - uiTextW(val[i]), y);
    oled.print(val[i]);
    oled.setTextColor(SSD1306_WHITE);
  }
  drawFooter(setEditing ? "U/D +/-  SEL ok" : "SEL set  BK back");
}

void updateOled() {
  if (!oledOk)
    return;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  if (mode == M_RUN) {
    drawRunScreen();
  } else {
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
    default:
      drawMenuScreen();
      break;
    }
  }
  oled.display();
}

// ================= FLASH CONFIG ============
void saveConfig() {
  prefs.begin("idlinebot", false);
  prefs.putBytes("pid", pidProf, sizeof(pidProf));
  prefs.putBytes("plan", plan, sizeof(plan));
  prefs.putUChar("pcnt", planCount);
  prefs.putUChar("apid", activePid);
  prefs.putUChar("base", baseSpeed);
  prefs.putUChar("rots", rotSpeed);
  prefs.putUChar("spd1", driveSpd1);
  prefs.putUChar("spd2", driveSpd2);
  prefs.putUChar("astep", accelStep);
  prefs.putInt("thr", threshold);
  prefs.putBool("dark", lineIsDark);
  prefs.putChar("mldir", motorLdir);
  prefs.putChar("mrdir", motorRdir);
  prefs.putBool("wifi", wifiOn);
  // Save per-sensor calibration
  prefs.putBytes("smin", sensorMin, sizeof(sensorMin));
  prefs.putBytes("smax", sensorMax, sizeof(sensorMax));
  prefs.putBytes("sthr", sensorThr, sizeof(sensorThr));
  prefs.putBool("cal", calibrated);
  prefs.end();
}

void loadConfig() {
  prefs.begin("idlinebot", true);
  if (prefs.isKey("pid"))
    prefs.getBytes("pid", pidProf, sizeof(pidProf));
  if (prefs.isKey("plan"))
    prefs.getBytes("plan", plan, sizeof(plan));
  planCount = prefs.getUChar("pcnt", 0);
  activePid = prefs.getUChar("apid", 2);
  baseSpeed = prefs.getUChar("base", 70);
  rotSpeed = prefs.getUChar("rots", 85);
  driveSpd1 = prefs.getUChar("spd1", 55);
  driveSpd2 = prefs.getUChar("spd2", 85);
  accelStep = prefs.getUChar("astep", 10);
  threshold = prefs.getInt("thr", 45);
  lineIsDark = prefs.getBool("dark", true);
  motorLdir = prefs.getChar("mldir", 1);
  motorRdir = prefs.getChar("mrdir", 1);
  motorL.setDir(motorLdir); // apply saved polarity
  motorR.setDir(motorRdir);
  wifiOn = prefs.getBool("wifi", true);
  // Load per-sensor calibration
  if (prefs.isKey("smin"))
    prefs.getBytes("smin", sensorMin, sizeof(sensorMin));
  if (prefs.isKey("smax"))
    prefs.getBytes("smax", sensorMax, sizeof(sensorMax));
  if (prefs.isKey("sthr"))
    prefs.getBytes("sthr", sensorThr, sizeof(sensorThr));
  calibrated = prefs.getBool("cal", false);
  prefs.end();
}

// ================= JSON ====================
String cfgJson() {
  String j = "{\"type\":\"cfg\",\"pid\":[";
  for (int i = 0; i < 5; i++) {
    j += "[" + String(pidProf[i].kp, 3) + "," + String(pidProf[i].ki, 4) + "," +
         String(pidProf[i].kd, 2) + "]";
    if (i < 4)
      j += ",";
  }
  j += "],\"apid\":" + String(activePid) + ",\"base\":" + String(baseSpeed) +
       ",\"rots\":" + String(rotSpeed) + ",\"spd1\":" + String(driveSpd1) +
       ",\"spd2\":" + String(driveSpd2) + ",\"step\":" + String(accelStep) +
       ",\"thr\":" + String(threshold) +
       ",\"dark\":" + String(lineIsDark ? 1 : 0) +
       ",\"cal\":" + String(calibrated ? 1 : 0) + ",\"plan\":[";
  for (int i = 0; i < planCount; i++) {
    j += "[" + String(plan[i].junctions) + "," + String(plan[i].action) + "," +
         String(plan[i].speed) + "," + String(plan[i].pid) + "," +
         String(plan[i].color) + "]";
    if (i < planCount - 1)
      j += ",";
  }
  j += "]}";
  return j;
}

String telJson() {
  String j = "{\"type\":\"tel\",\"s\":" + String(sensorMask) +
             ",\"m\":" + String((int)mode) + ",\"st\":" + String(currentStep) +
             ",\"j\":" + String(junctionsSeen) + ",\"e\":" + String(error, 1) +
             ",\"fan\":" + String(fanOn ? 1 : 0) + "}";
  return j;
}

// ================= WEBSOCKET ===============
void handleMsg(String msg) {
  if (msg == "CMD:START") {
    startRun();
    return;
  }
  if (msg == "CMD:STOP") {
    stopAll();
    return;
  }
  if (msg == "CMD:SAVE") {
    saveConfig();
    ws.textAll("{\"type\":\"saved\"}");
    return;
  }
  if (msg == "CMD:CALIB") {
    calibrateSensors();
    // Send calibration results back to dashboard
    String calMsg = "{\"type\":\"calib\",\"ok\":" + String(calibrated ? 1 : 0) +
                    ",\"dark\":" + String(lineIsDark ? 1 : 0) + ",\"thr\":[";
    for (int i = 0; i < NUM_SENSORS; i++) {
      calMsg += String(sensorThr[i]);
      if (i < NUM_SENSORS - 1)
        calMsg += ",";
    }
    calMsg += "]}";
    ws.textAll(calMsg);
    ws.textAll(cfgJson());
    return;
  }
  if (msg == "CMD:CLEARPLAN") {
    planCount = 0;
    return;
  }

  int c1 = msg.indexOf(':');
  if (c1 < 0)
    return;
  String key = msg.substring(0, c1);
  String val = msg.substring(c1 + 1);

  if (key == "PID")
    activePid = constrain(val.toInt(), 0, 4);
  else if (key == "BASE")
    baseSpeed = constrain(val.toInt(), 0, 100);
  else if (key == "ROTS")
    rotSpeed = constrain(val.toInt(), 0, 100);
  else if (key == "SPD1")
    driveSpd1 = constrain(val.toInt(), 0, 100);
  else if (key == "SPD2")
    driveSpd2 = constrain(val.toInt(), 0, 100);
  else if (key == "STEP")
    accelStep = constrain(val.toInt(), 0, 100);
  else if (key == "THR")
    threshold = val.toInt();
  else if (key == "COLOR")
    lineIsDark = (val.toInt() == 0);
  else if (key == "GAIN") { // GAIN:idx,kp,ki,kd
    int idx;
    float kp, ki, kd;
    if (sscanf(val.c_str(), "%d,%f,%f,%f", &idx, &kp, &ki, &kd) == 4 &&
        idx >= 0 && idx < 5)
      pidProf[idx] = {kp, ki, kd};
  } else if (key == "PLAN") { // PLAN:junctions,action,speed,pid,color
    int j, a, s, p, c;
    if (sscanf(val.c_str(), "%d,%d,%d,%d,%d", &j, &a, &s, &p, &c) == 5 &&
        planCount < MAX_STEPS)
      plan[planCount++] = {(uint8_t)j, (uint8_t)a, (uint8_t)s, (uint8_t)p,
                           (uint8_t)c};
  } else if (key == "RC") {
    if (val != "EXIT")
      mode = M_RC;
    int s1 = pct2pwm(driveSpd1);
    if (val == "F") {
      rcL = s1;
      rcR = s1;
    } else if (val == "B") {
      rcL = -s1;
      rcR = -s1;
    } else if (val == "L") {
      rcL = -s1;
      rcR = s1;
    } else if (val == "R") {
      rcL = s1;
      rcR = -s1;
    } else if (val == "F2") {
      rcL = rcR = pct2pwm(driveSpd2);
    } else if (val == "S") {
      rcL = 0;
      rcR = 0;
    } else if (val == "FAN") {
      fanOn = !fanOn;
      digitalWrite(FAN_PIN, fanOn);
    } else if (val == "PICK") {
      arm.write(35);
    } else if (val == "PLACE") {
      arm.write(120);
    } else if (val == "EXIT") {
      stopAll();
    }
  }
}

void onWsEvent(AsyncWebSocket *s, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("WS client #%u connected from %s\n", client->id(),
                  client->remoteIP().toString().c_str());
    client->text(cfgJson());
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("WS client #%u disconnected\n", client->id());
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (info->final && info->index == 0 && info->len == len &&
        info->opcode == WS_TEXT) {
      String msg;
      msg.reserve(len);
      for (size_t i = 0; i < len; i++)
        msg += (char)data[i];
      handleMsg(msg);
    }
  }
}

// ================= DASHBOARD (HTML) ========
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>IDLineBot</title>
<style>
:root{--bg:#0e1116;--card:#161b22;--acc:#2f81f7;--txt:#e6edf3;--mut:#8b949e;--ok:#3fb950;--bad:#f85149}
*{box-sizing:border-box;font-family:system-ui,Arial}
body{margin:auto;background:var(--bg);color:var(--txt);padding:10px;max-width:640px}
h1{font-size:18px;display:flex;justify-content:space-between;align-items:center}
.card{background:var(--card);border:1px solid #21262d;border-radius:10px;padding:12px;margin:10px 0}
.card h2{font-size:13px;color:var(--mut);margin:0 0 8px;text-transform:uppercase;letter-spacing:1px}
.sensors{display:flex;gap:3px;justify-content:center}
.dot{width:5.2%;aspect-ratio:1;border-radius:3px;background:#21262d}
.dot.on{background:var(--acc)}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.btn{flex:1;padding:12px 8px;border:0;border-radius:8px;background:#21262d;color:var(--txt);font-weight:700;font-size:14px}
.btn:active{transform:scale(.97)}
.b-start{background:var(--ok);color:#04120a}
.b-stop{background:var(--bad);color:#170505}
.chip{padding:8px 12px;border-radius:20px;background:#21262d;border:1px solid #30363d;font-size:13px}
.chip.sel{background:var(--acc);border-color:var(--acc);color:#04121f;font-weight:700}
.sl{width:100%}
label{font-size:12px;color:var(--mut)}
input[type=number]{width:70px;background:#0e1116;border:1px solid #30363d;color:var(--txt);border-radius:6px;padding:6px}
select{background:#0e1116;border:1px solid #30363d;color:var(--txt);border-radius:6px;padding:6px}
table{width:100%;border-collapse:collapse;font-size:12px}
td,th{padding:4px;text-align:center}
.stat{font-size:12px;color:var(--mut)}
#conn{width:10px;height:10px;border-radius:50%;background:var(--bad);display:inline-block}
#conn.ok{background:var(--ok)}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
</style></head><body>
<h1>IDLineBot <span class="stat">re-creation <span id="conn"></span></span></h1>

<div class="card"><h2>Sensors</h2>
<div class="sensors" id="sens"></div>
<div class="stat" id="stat">mode: IDLE</div></div>

<div class="card"><h2>Run</h2>
<div class="row">
<button class="btn b-start" onclick="send('CMD:START')">START</button>
<button class="btn b-stop" onclick="send('CMD:STOP')">STOP</button>
<button class="btn" id="calibBtn" onclick="doCalib()">CALIB</button>
</div>
<div class="stat" id="calStat" style="margin-top:6px"></div>
<div class="row" style="margin-top:8px">
<span class="chip" id="c0" onclick="setColor(0)">BLACK LINE</span>
<span class="chip" id="c1" onclick="setColor(1)">WHITE LINE</span>
</div></div>

<div class="card"><h2>PID Profile</h2>
<div class="row" id="pids"></div>
<div class="row" style="margin-top:8px">
<label>Kp <input type="number" id="kp" step="0.1"></label>
<label>Ki <input type="number" id="ki" step="0.001"></label>
<label>Kd <input type="number" id="kd" step="1"></label>
<button class="btn" style="flex:0" onclick="sendGain()">SET</button>
</div></div>

<div class="card"><h2>Speeds</h2><div id="sliders"></div></div>

<div class="card"><h2>Plan</h2>
<table id="ptab"></table>
<div class="row" style="margin-top:8px">
<button class="btn" onclick="addStep()">+ ADD STEP</button>
<button class="btn" onclick="applyPlan()">APPLY PLAN</button>
</div></div>

<div class="card"><h2>Remote Control</h2>
<div class="pad">
<span></span><button class="btn" ontouchstart="send('RC:F')" onmousedown="send('RC:F')" ontouchend="send('RC:S')" onmouseup="send('RC:S')">&#9650;</button><span></span>
<button class="btn" ontouchstart="send('RC:L')" onmousedown="send('RC:L')" ontouchend="send('RC:S')" onmouseup="send('RC:S')">&#9664;</button>
<button class="btn" onclick="send('RC:S')">&#9632;</button>
<button class="btn" ontouchstart="send('RC:R')" onmousedown="send('RC:R')" ontouchend="send('RC:S')" onmouseup="send('RC:S')">&#9654;</button>
<span></span><button class="btn" ontouchstart="send('RC:B')" onmousedown="send('RC:B')" ontouchend="send('RC:S')" onmouseup="send('RC:S')">&#9660;</button><span></span>
</div>
<div class="row" style="margin-top:8px">
<button class="btn" onclick="send('RC:FAN')">FAN</button>
<button class="btn" onclick="send('RC:PICK')">PICK</button>
<button class="btn" onclick="send('RC:PLACE')">PLACE</button>
<button class="btn" onclick="send('RC:EXIT')">EXIT RC</button>
</div></div>

<div class="card"><div class="row">
<button class="btn" onclick="send('CMD:SAVE')">SAVE CONFIG TO FLASH</button>
</div></div>

<script>
const ACT=["STRAIGHT","TURN LEFT","TURN RIGHT","U-TURN","STOP","FAN ON","FAN OFF","PICK","PLACE"];
const MODES=["IDLE","RUN","RC"];
let ws,cfg=null,planData=[];
const $=id=>document.getElementById(id);

const NS=16; // 16-channel sensor array
for(let i=0;i<NS;i++){let d=document.createElement('div');d.className='dot';d.id='d'+i;$('sens').appendChild(d);}
for(let i=0;i<5;i++){let s=document.createElement('span');s.className='chip';s.id='p'+i;s.textContent='PID '+(i+1);
  s.onclick=()=>{send('PID:'+i);if(cfg){cfg.apid=i;refresh();}};$('pids').appendChild(s);}

const SL=[["BASE","Follow speed","base"],["ROTS","Rotation speed","rots"],["SPD1","Drive speed 1","spd1"],["SPD2","Drive speed 2","spd2"],["STEP","Accel step","step"]];
SL.forEach(([cmd,lbl,key])=>{let w=document.createElement('div');
  w.innerHTML=`<label>${lbl} <span id="v_${key}"></span>%</label><input class="sl" type="range" min="0" max="100" id="s_${key}" oninput="upS('${cmd}','${key}',this.value)">`;
  $('sliders').appendChild(w);});
function upS(cmd,key,v){$('v_'+key).textContent=v;send(cmd+':'+v);}
function setColor(c){send('COLOR:'+c);if(cfg){cfg.dark=(c==0)?1:0;refresh();}}
function sendGain(){if(!cfg)return;send(`GAIN:${cfg.apid},${$('kp').value},${$('ki').value},${$('kd').value}`);
  cfg.pid[cfg.apid]=[+$('kp').value,+$('ki').value,+$('kd').value];}
function doCalib(){
  send('CMD:CALIB');
  $('calibBtn').textContent='Sweep over line...';
  $('calibBtn').style.background='#d29922';
  $('calStat').textContent='Calibrating... move robot over line for 7 sec';
}

function addStep(j=1,a=0,s=70,p=2,c=0){planData.push([j,a,s,p,c]);drawPlan();}
function delStep(i){planData.splice(i,1);drawPlan();}
function drawPlan(){
  let t=$('ptab');
  t.innerHTML='<tr><th>#</th><th>Junctions</th><th>Action</th><th>Spd%</th><th>PID</th><th>Line</th><th></th></tr>';
  planData.forEach((st,i)=>{let r=t.insertRow();
    r.innerHTML=`<td>${i+1}</td>
    <td><input type="number" min="1" max="20" value="${st[0]}" onchange="planData[${i}][0]=+this.value"></td>
    <td><select onchange="planData[${i}][1]=+this.value">${ACT.map((a,k)=>`<option value="${k}" ${k==st[1]?'selected':''}>${a}</option>`).join('')}</select></td>
    <td><input type="number" min="0" max="100" value="${st[2]}" onchange="planData[${i}][2]=+this.value"></td>
    <td><select onchange="planData[${i}][3]=+this.value">${[0,1,2,3,4].map(k=>`<option value="${k}" ${k==st[3]?'selected':''}>PID ${k+1}</option>`).join('')}</select></td>
    <td><select onchange="planData[${i}][4]=+this.value"><option value="0" ${st[4]==0?'selected':''}>BLACK</option><option value="1" ${st[4]==1?'selected':''}>WHITE</option></select></td>
    <td><button class="btn" style="padding:4px 8px" onclick="delStep(${i})">&#10005;</button></td>`;});
}
function applyPlan(){send('CMD:CLEARPLAN');planData.forEach(st=>send('PLAN:'+st.join(',')));}

function refresh(){
  if(!cfg)return;
  for(let i=0;i<5;i++)$('p'+i).classList.toggle('sel',i==cfg.apid);
  $('c0').classList.toggle('sel',cfg.dark==1);
  $('c1').classList.toggle('sel',cfg.dark==0);
  let g=cfg.pid[cfg.apid];$('kp').value=g[0];$('ki').value=g[1];$('kd').value=g[2];
  SL.forEach(([cmd,lbl,key])=>{$('s_'+key).value=cfg[key];$('v_'+key).textContent=cfg[key];});
}

function initWS(){
  ws=new WebSocket(`ws://${location.hostname}/ws`);
  ws.onopen=()=>$('conn').classList.add('ok');
  ws.onclose=()=>{$('conn').classList.remove('ok');setTimeout(initWS,2000);};
  ws.onmessage=e=>{
    let d=JSON.parse(e.data);
    if(d.type=='cfg'){cfg=d;planData=d.plan.map(x=>x.slice());refresh();drawPlan();
      $('calStat').textContent=d.cal?'✅ Calibrated (thr: '+d.thr+')':'⚠️ Not calibrated';}
    else if(d.type=='tel'){
      for(let i=0;i<NS;i++)$('d'+i).classList.toggle('on',(d.s>>i)&1);
      $('stat').textContent=`mode: ${MODES[d.m]} | step: ${d.st+1} | junctions: ${d.j} | error: ${d.e} | fan: ${d.fan?'ON':'OFF'}`;
    }
    else if(d.type=='calib'){
      $('calibBtn').textContent='CALIB';
      $('calibBtn').style.background='';
      let msg=d.ok?'✅ Calibration OK!':'⚠️ Weak calibration (low sensor range)';
      msg+=' | Line: '+(d.dark?'BLACK':'WHITE');
      msg+='\nThresholds: '+d.thr.join(', ');
      $('calStat').textContent=msg.split('\n')[0];
      alert(msg);
    }
    else if(d.type=='saved')alert('Config saved to flash');
  };
}
function send(m){if(ws&&ws.readyState==1)ws.send(m);}
initWS();drawPlan();
</script>
</body></html>
)rawliteral";

// ================= WIFI CONTROL ============
// Bring the SoftAP + dashboard fully up, or completely down. When off, the
// radio is powered off so the ESP32 creates no hotspot at all.
void applyWifi(bool on) {
  if (on) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    server.begin();
    Serial.print("Dashboard: http://");
    Serial.println(WiFi.softAPIP());
  } else {
    ws.closeAll();
    server.end();
    WiFi.softAPdisconnect(true); // stop AP + drop clients
    WiFi.mode(WIFI_OFF);         // power down radio -> no hotspot
    Serial.println("WiFi disabled (no hotspot).");
  }
}

// ================= SETUP / LOOP ============
void setup() {
  Serial.begin(115200);

  pinMode(s0Pin, OUTPUT);
  pinMode(s1Pin, OUTPUT);
  pinMode(s2Pin, OUTPUT);
  pinMode(s3Pin, OUTPUT);
  pinMode(analogZPin, INPUT);
  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_STOP, INPUT_PULLUP);
  pinMode(BTN_MENU, INPUT_PULLUP);
  pinMode(BTN_SET, INPUT_PULLUP);
  pinMode(FAN_PIN, OUTPUT);
  digitalWrite(FAN_PIN, LOW);
  arm.attach(SERVO_PIN);
  arm.write(90);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (oledOk) {
    oled.clearDisplay();
    oled.display();
  }

  motorL.begin();
  motorR.begin();

  loadConfig();
  // Don't auto-calibrate on boot — loadConfig() restores saved calibration.
  // User should press CALIB and sweep the robot over the line.
  if (calibrated) {
    Serial.println("Loaded saved calibration from flash.");
  } else {
    Serial.println("No calibration found. Press CALIB and sweep over line.");
  }
  motorStop();

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    req->send_P(200, "text/html", INDEX_HTML);
  });
  applyWifi(wifiOn); // start SoftAP + dashboard only if WiFi is enabled
}

void loop() {
  updateButtons();

  if (mode == M_RUN) {
    runTick();
  } else if (mode == M_RC) {
    readSensors(lineIsDark);
    motorL.drive(rcL);
    motorR.drive(rcR);
  } else {
    // Menu / sensor / analog / motor-test all live here (mode == M_IDLE).
    if (uiState == S_ANALOG)
      readAllChannels(); // capture raw 12-bit ADC for all 16 channels
    else
      readSensors(lineIsDark); // keep dashboard + digital sensor view live

    if (uiState == S_MOTOR) {
      motorL.drive(testL ? pct2pwm(testSpeed) : 0);
      motorR.drive(testR ? pct2pwm(testSpeed) : 0);
    } else {
      motorStop();
    }
  }

  if (wifiOn && millis() - lastTelemetry > 100) {
    lastTelemetry = millis();
    ws.textAll(telJson());
    ws.cleanupClients();
  }

  // OLED refresh — slower while line following to keep the PID loop fast
  unsigned long oledIv = (mode == M_RUN) ? 500 : 200;
  if (millis() - lastOled > oledIv) {
    lastOled = millis();
    updateOled();
  }
}