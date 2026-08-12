#include "Motor.h"

Motor::Motor(uint8_t ena,
             uint8_t in1,
             uint8_t in2,
             uint8_t enb,
             uint8_t in3,
             uint8_t in4)
{
    ENA = ena;
    IN1 = in1;
    IN2 = in2;

    ENB = enb;
    IN3 = in3;
    IN4 = in4;
}

void Motor::begin()
{
    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);

    pinMode(ENB, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    stop();
}

void Motor::forward(int pwmLeft, int pwmRight)
{
    analogWrite(ENA, pwmLeft);
    analogWrite(ENB, pwmRight);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void Motor::backward(int pwmLeft, int pwmRight)
{
    analogWrite(ENA, pwmLeft);
    analogWrite(ENB, pwmRight);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
}

void Motor::turnLeft(int pwmLeft, int pwmRight)
{
    analogWrite(ENA, pwmLeft);
    analogWrite(ENB, pwmRight);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void Motor::turnRight(int pwmLeft, int pwmRight)
{
    analogWrite(ENA, pwmLeft);
    analogWrite(ENB, pwmRight);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
}

void Motor::stop()
{
    analogWrite(ENA, 0);
    analogWrite(ENB, 0);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}