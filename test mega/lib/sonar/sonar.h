#ifndef SONAR_H
#define SONAR_H

#include <Arduino.h>

class Sonar
{
public:

    Sonar(
        int trigR, int echoR,
        int trigDR, int echoDR,
        int trigM, int echoM,
        int trigDL, int echoDL,
        int trigL, int echoL);

    void begin();

    void scan();

    int getDistance(uint8_t index);

    int* getArray();

private:

    int trigPin[5];
    int echoPin[5];

    int distance[5];

    int readSensor(int trig,int echo);

};

#endif