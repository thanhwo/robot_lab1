#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>

class Encoder
{
private:
    uint8_t leftA;
    uint8_t leftB;

    uint8_t rightA;
    uint8_t rightB;

public:
    volatile long leftCount;
    volatile long rightCount;

    Encoder(uint8_t LA,
            uint8_t LB,
            uint8_t RA,
            uint8_t RB);

    void begin();

    void readLeft();

    void readRight();

    long getLeft();

    long getRight();

    void reset();
};

extern Encoder* encoderInstance;

void ISR_Left();
void ISR_Right();

#endif