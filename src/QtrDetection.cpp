#include <QTRSensors.h>
#include "QtrDetection.h"
QTRSensors qtr;

static constexpr uint16_t CALIB_MS = 1000;
static constexpr uint16_t LINE_THRESHOLD = 700;
static constexpr uint16_t QTR_TIMEOUT_US = 2000;

static constexpr uint8_t QTR_PINS[] = {A0, 2};   // two QTR-1RC sensors
static constexpr uint8_t QTR_COUNT  = sizeof(QTR_PINS) / sizeof(QTR_PINS[0]);

// Raw/calibrated buffers
uint16_t qtrValues[QTR_COUNT] = {0, 0};

// Simple state for edge detection
bool lastLine[QTR_COUNT] = {false, false};

QtrDetection::QtrDetection(int pin1, int pin2) : _pin1(pin1), _pin2(pin2) {
}

void QtrDetection::init() {
  qtr.setTypeRC();
  qtr.setSensorPins(QTR_PINS, QTR_COUNT);
  qtr.setTimeout(QTR_TIMEOUT_US);
}

void QtrDetection::calibrate() {
  unsigned long startTime = millis();
  while (millis() - startTime < CALIB_MS) {
    qtr.calibrate();
  }
}

uint16_t QtrDetection::readSensorsL() {
  qtr.read(qtrValues);
  return qtrValues[0];
}

uint16_t QtrDetection::readSensorsR() {
  qtr.read(qtrValues);
  return qtrValues[1];
}
bool QtrDetection::isLOnLine() {
  uint16_t reading = readSensorsL();
  bool onLine = reading > LINE_THRESHOLD;
  return onLine;
}

bool QtrDetection::isROnLine() {
  uint16_t reading = readSensorsR();
  bool onLine = reading > LINE_THRESHOLD;
  return onLine;
}