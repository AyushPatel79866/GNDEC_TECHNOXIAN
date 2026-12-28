
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <Wire.h>


// ================= PINS ====================
// ---- ESP32-S3 wiring ----
const int s0Pin = 10, s1Pin = 11, s2Pin = 12, s3Pin = 13; // MUX S0..S3
const int analogZPin = 1; // MUX SIG/COM (ADC1). MUX EN is tied to GND.

// Buttons drive the on-device OLED menu:
//   BTN1 = UP | BTN2 = DOWN | BTN3 = SELECT/EDIT | BTN4 = BACK/STOP
#define BTN_START 16 // Button 1: UP  (move selection up / increase value)
#define BTN_MENU 15  // Button 2: DOWN (move selection down / decrease value)
#define BTN_SET 18   // Button 3: SELECT / toggle EDIT
#define BTN_STOP 17  // Button 4: BACK (exit screen) / STOP during a run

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
uint8_t driveSpd1 = 55; // % drive speed (kept for plan actions)
uint8_t driveSpd2 = 85; // % fast drive speed
uint8_t accelStep = 10; // % speed ramp step (reserved)
int threshold = 45;     // raw ADC threshold
bool lineIsDark = true;
int8_t motorLdir = 1; // left motor polarity: 1 = normal, -1 = reversed
int8_t motorRdir = 1; // right motor polarity: 1 = normal, -1 = reversed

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
enum Mode : uint8_t { M_IDLE = 0, M_RUN = 1 };
volatile Mode mode = M_IDLE;

#define NUM_SENSORS 16 // 16-ch C-shaped array on MUX channels 0..13
int sensorBits[NUM_SENSORS];
uint16_t sensorMask = 0;
float error = 0, lastError = 0, integral = 0;
const float I_MAX = 200;

// ---- Per-sensor calibration ----
int sensorMin[NUM_SENSORS]; // ADC when sensor is OFF the line (background)
int sensorMax[NUM_SENSORS]; // ADC when sensor is ON the line
int sensorThr[NUM_SENSORS]; // per-sensor threshold = (min+max)/2
bool calibrated = false;

// Weights reflecting C-shaped geometry: outer sensors curve inward,
// so their effective lateral position is less extreme than a straight bar.
const float sensorPos[NUM_SENSORS] = {-90, -78, -66, -54, -42, -30, -18, -6,
                                      6,   18,  30,  42,  54,  66,  78,  90};

uint8_t currentStep = 0;
uint8_t junctionsSeen = 0;
bool onJunction = false;
unsigned long lastJunctionTime = 0;
const unsigned long JUNCTION_COOLDOWN = 400; // ms between junction triggers
unsigned long lineLostTime = 0;              // for line-lost timeout

bool fanOn = false;

Preferences prefs;

unsigned long lastOled = 0;
unsigned long lastDebounce = 0;
// Edge-detect state for the 4 buttons (used as UP/DOWN/SELECT/BACK).
int lastUpState = HIGH, lastDownState = HIGH, lastSelState = HIGH,
    lastBackState = HIGH;

// ---- On-device OLED menu ----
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
bool setEditing = false; // editing the B/W threshold value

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

// Forward declaration (menu calls it before its definition).
void saveConfig();

// ----------- CALIBRATION: timed sweep -----------
// Move the robot over the line by hand for ~7 seconds. The routine captures
// min/max per sensor and computes per-sensor thresholds.
void calibrateSensors() {
  // Initialize min/max to opposite extremes
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }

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
  // few sensors saw the line. Line color is chosen from the Line menu and
  // left untouched here.
  threshold = fallbackThr;
  calibrated = (goodCount >= 3);

  Serial.printf("CALIBRATION DONE: avgThreshold=%d, goodSensors=%d, "
                "calibrated=%d\n",
                threshold, goodCount, calibrated);

  // Show results on OLED (rounded-header UI style)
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
      int x = 1 + i * 9;
      oled.drawRoundRect(x, 62 - 22, 8, 22, 1, SSD1306_WHITE);
      oled.fillRoundRect(x, 62 - h, 8, h, 1, SSD1306_WHITE);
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
  return sensorBits[0] && sensorBits[1] && sensorBits[2] && sensorBits[3] && centerOnLine();
}
bool nodeRight() {
  return sensorBits[11] && sensorBits[12] && sensorBits[13] && sensorBits[14] && centerOnLine();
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
    setEditing = false;
    uiState = S_SETTINGS;
    break; // settings (threshold)
  case 9:
    saveConfig();
    menuFlash = millis();
    break; // Save to flash
  }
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
    setEditing = !setEditing; // edit B/W threshold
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
    if (setEditing)
      setEditing = false;
    else {
      saveConfig(); // persist threshold
      uiState = S_MENU;
    }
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

// ================= OLED UI (on-device menu, 128x64) ==========
// A cleaner, more consistent look: every screen shares a rounded title
// bar and a bottom hint bar, the current row gets a rounded highlight,
// the main menu shows each setting's live value inline and scrolls in a
// 4-row window, speeds are shown as progress bars, and the run screen
// has a live "line position" tracker driven by the PID error.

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

  // Live 14-cell sensor bar
  for (int i = 0; i < NUM_SENSORS; i++) {
    int x = 1 + i * 9;
    if (sensorBits[i])
      oled.fillRoundRect(x, 16, 8, 9, 1, SSD1306_WHITE);
    else
      oled.drawRoundRect(x, 16, 8, 9, 1, SSD1306_WHITE);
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
      snprintf(valBuf, sizeof(valBuf), "%d", threshold);
      break; // Settings (threshold)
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
    int x = 1 + i * 9;
    if (sensorBits[i])
      oled.fillRoundRect(x, 16, 8, 26, 1, SSD1306_WHITE);
    else
      oled.drawRoundRect(x, 16, 8, 26, 1, SSD1306_WHITE);
  }
  oled.drawFastVLine(64, 15, 28, SSD1306_WHITE); // center guide
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(4, 45);
  oled.print("err ");
  oled.print(getLineError(), 0);
  drawFooter("BTN4 = BACK");
}

// Raw 12-bit ADC values for all 16 MUX channels, laid out as a 4x4 numeric
// grid (channel = row*4 + col, i.e. reading order 0..15).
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

// Settings: Threshold is the raw ADC cutoff that separates a black line from a
// white one (uncalibrated: dark line = ADC above it, white line = below it).
void drawSettingsScreen() {
  drawHeader("SETTINGS", "");
  int y = 24;
  if (setEditing) { // numeric field being edited = solid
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
  //arm.attach(SERVO_PIN);
 // arm.write(90);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (!oledOk) {
  Serial.println("OLED initialization FAILED");
  while (1);
} else {
  Serial.println("OLED initialized");
}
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

  // Draw the initial menu so the OLED isn't blank before the first button.
  updateOled();
}

void loop() {
  updateButtons();

  if (mode == M_RUN) {
    runTick();
  } else {
    // Menu / sensor / analog / motor-test all live here (mode == M_IDLE).
    if (uiState == S_ANALOG)
      readAllChannels(); // capture raw 12-bit ADC for all 16 channels
    else
      readSensors(lineIsDark); // keep the digital sensor view live

    if (uiState == S_MOTOR) {
      motorL.drive(testL ? pct2pwm(testSpeed) : 0);
      motorR.drive(testR ? pct2pwm(testSpeed) : 0);
    } else {
      motorStop();
    }
  }

  // OLED refresh — slower while line following to keep the PID loop fast
  unsigned long oledIv = (mode == M_RUN) ? 500 : 200;
  if (millis() - lastOled > oledIv) {
    lastOled = millis();
    updateOled();
  }
}
