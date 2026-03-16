#include "ultra.h"
Ultra::Ultra(int trigPin, int echoPin) {
    _trigPin = trigPin;
    _echoPin = echoPin;   
}
void Ultra::init() {
    pinMode(_trigPin, OUTPUT);
    pinMode(_echoPin, INPUT);   
}
long Ultra::getDistanceCM() {
    digitalWrite(_trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(_trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(_trigPin, LOW);
    long duration = pulseIn(_echoPin, HIGH);
    long distanceCM = duration * 0.034 / 2;
    return distanceCM;   
}