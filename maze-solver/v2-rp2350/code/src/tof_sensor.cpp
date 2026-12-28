#include "tof_sensor.h"
#include "config.h"
#include <VL53L0X.h>

// sensor1 = Left 45°, sensor2 = Front 0°, sensor3 = Right 45°
VL53L0X sensor_left_45, sensor_front, sensor_right_45;

void initToFSensor() {
  pinMode(XSHUT_LEFT_45, OUTPUT); pinMode(XSHUT_FRONT, OUTPUT); pinMode(XSHUT_RIGHT_45, OUTPUT);
  digitalWrite(XSHUT_LEFT_45, LOW); digitalWrite(XSHUT_FRONT, LOW); digitalWrite(XSHUT_RIGHT_45, LOW);
  delay(10);

  digitalWrite(XSHUT_LEFT_45, HIGH); delay(10); sensor_left_45.init(); sensor_left_45.setAddress(0x30);
  digitalWrite(XSHUT_FRONT, HIGH);   delay(10); sensor_front.init();   sensor_front.setAddress(0x31);
  digitalWrite(XSHUT_RIGHT_45, HIGH); delay(10); sensor_right_45.init(); sensor_right_45.setAddress(0x32);

  sensor_left_45.setTimeout(500); sensor_front.setTimeout(500); sensor_right_45.setTimeout(500);
  sensor_left_45.startContinuous(); sensor_front.startContinuous(); sensor_right_45.startContinuous();
}

void readToF(uint16_t &d1, uint16_t &d2, uint16_t &d3, String &l, String &r, String &f) {
  d1 = sensor_left_45.readRangeContinuousMillimeters();
  d2 = sensor_front.readRangeContinuousMillimeters();
  d3 = sensor_right_45.readRangeContinuousMillimeters();

  l = sensor_left_45.timeoutOccurred()  ? "Timeout" : String(d1) + " mm (L45)";
  f = sensor_front.timeoutOccurred()    ? "Timeout" : String(d2) + " mm (F)";
  r = sensor_right_45.timeoutOccurred() ? "Timeout" : String(d3) + " mm (R45)";
}

void readToFDistance(uint16_t &left, uint16_t &right, uint16_t &front) {
  left = sensor_left_45.readRangeContinuousMillimeters();
  if (sensor_left_45.timeoutOccurred()) left = 10000;

  front = sensor_front.readRangeContinuousMillimeters();
  if (sensor_front.timeoutOccurred()) front = 10000;

  right = sensor_right_45.readRangeContinuousMillimeters();
  if (sensor_right_45.timeoutOccurred()) right = 10000;
}

void readToFProjectedDistance(uint16_t &left_perp_mm, uint16_t &right_perp_mm, uint16_t &front_mm) {
  uint16_t raw_l, raw_r, raw_f;
  readToFDistance(raw_l, raw_r, raw_f);

  front_mm = raw_f;
  left_perp_mm  = (raw_l < 5000) ? (uint16_t)(raw_l * SIN_45_DEG) : 10000;
  right_perp_mm = (raw_r < 5000) ? (uint16_t)(raw_r * SIN_45_DEG) : 10000;
}

