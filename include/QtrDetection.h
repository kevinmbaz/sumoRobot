#ifndef QTRDETECTION_H
#define QTRDETECTION_H
#include <QTRSensors.h>
#include <Arduino.h>

extern QTRSensors qtr;
class QtrDetection {
public:
  QtrDetection(int pin1, int pin2);
  void init();
  uint16_t readSensorsL();
  uint16_t readSensorsR();
  void calibrate();
  bool isLOnLine();
  bool isROnLine();

private:
  uint8_t _pin1;
  uint8_t _pin2;
};

#endif