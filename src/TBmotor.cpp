#include "TBMotor.h"
#include <Arduino.h>
TBMotor::TBMotor(int AIN1, int AIN2, int PWMA, int BIN1, int BIN2, int PWMB) {
    _AIN1 = AIN1;
    _AIN2 = AIN2;
    _PWMA = PWMA;
    _BIN1 = BIN1;
    _BIN2 = BIN2;
    _PWMB = PWMB;
}
void TBMotor::init() {
    pinMode(_AIN1, OUTPUT);
    pinMode(_AIN2, OUTPUT);
    pinMode(_PWMA, OUTPUT);
    pinMode(_BIN1, OUTPUT);
    pinMode(_BIN2, OUTPUT);
    pinMode(_PWMB, OUTPUT);

}
void TBMotor::setSpeed(int speed) {
    analogWrite(_PWMA, speed);
    analogWrite(_PWMB, speed);
}
void TBMotor::stop() {
    digitalWrite(_AIN1, LOW);
    digitalWrite(_AIN2, LOW);
    digitalWrite(_BIN1, LOW);
    digitalWrite(_BIN2, LOW);
}
void TBMotor::turnRight() {
    digitalWrite(_AIN1, HIGH);
    digitalWrite(_AIN2, LOW);
    digitalWrite(_BIN1, HIGH);
    digitalWrite(_BIN2, LOW);
}
void TBMotor::turnLeft() {
    digitalWrite(_AIN1, LOW);
    digitalWrite(_AIN2, HIGH);
    digitalWrite(_BIN1, LOW);
    digitalWrite(_BIN2, HIGH);
}
void TBMotor::backward() {
    digitalWrite(_AIN1, LOW);
    digitalWrite(_AIN2, HIGH);
    digitalWrite(_BIN1, HIGH);
    digitalWrite(_BIN2, LOW);
}
void TBMotor::forward() {
    digitalWrite(_AIN1, HIGH);
    digitalWrite(_AIN2, LOW);
    digitalWrite(_BIN1, LOW);
    digitalWrite(_BIN2, HIGH);
}
