#ifndef ULTRA_H
#define ULTRA_H
#include <Arduino.h>

class Ultra {
public:
    Ultra(int trigPin, int echoPin);
    void init();
    long getDistanceCM();   
private:
    int _trigPin;
    int _echoPin;   
};
#endif