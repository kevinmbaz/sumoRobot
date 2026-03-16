#ifndef TBMOTOR_H
#define TBMOTOR_H

class TBMotor {
public:
    TBMotor(int AIN1, int AIN2, int PWMA, int BIN1, int BIN2, int PWMB);
    void setSpeed(int speed);
    void init();
    void stop();
    void forward();
    void backward();  
    void turnLeft();
    void turnRight();
private:
    int _AIN1;
    int _AIN2;
    int _PWMA;
    int _BIN1;
    int _BIN2;
    int _PWMB;
};

#endif