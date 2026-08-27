#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

class Motor
{
private:
    uint8_t ENA, IN1, IN2;
    uint8_t ENB, IN3, IN4;

public:
    Motor(uint8_t ena,
          uint8_t in1,
          uint8_t in2,
          uint8_t enb,
          uint8_t in3,
          uint8_t in4);

    void begin();

    void forward(int pwmLeft, int pwmRight);

    void backward(int pwmLeft, int pwmRight);

    void turnLeft(int pwmLeft, int pwmRight);

    void turnRight(int pwmLeft, int pwmRight);
    
    void stop();
};

#endif