#include "Encoder.h"

Encoder* encoderInstance = nullptr;

Encoder::Encoder(uint8_t LA,
                 uint8_t LB,
                 uint8_t RA,
                 uint8_t RB)
{
    leftA = LA;
    leftB = LB;

    rightA = RA;
    rightB = RB;

    leftCount = 0;
    rightCount = 0;
}

void Encoder::begin()
{
    encoderInstance = this;

    pinMode(leftA, INPUT_PULLUP);
    pinMode(leftB, INPUT_PULLUP);

    pinMode(rightA, INPUT_PULLUP);
    pinMode(rightB, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(leftA), ISR_Left, RISING);
    attachInterrupt(digitalPinToInterrupt(rightA), ISR_Right, RISING);
}

void Encoder::readLeft()
{
    if (digitalRead(leftA) != digitalRead(leftB))
        leftCount--;
    else
        leftCount++;
}

void Encoder::readRight()
{
    if (digitalRead(rightA) != digitalRead(rightB))
        rightCount++;
    else
        rightCount--;
}

long Encoder::getLeft()
{
    noInterrupts();
    long value = leftCount;
    interrupts();
    return value;
}

long Encoder::getRight()
{
    noInterrupts();
    long value = rightCount;
    interrupts();
    return value;
}

void Encoder::reset()
{
    noInterrupts();
    leftCount = 0;
    rightCount = 0;
    interrupts();
}

void ISR_Left()
{
    encoderInstance->readLeft();
}

void ISR_Right()
{
    encoderInstance->readRight();
}