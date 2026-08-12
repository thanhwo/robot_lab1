#include "Sonar.h"

Sonar::Sonar(
    int trigR,int echoR,
    int trigDR,int echoDR,
    int trigM,int echoM,
    int trigDL,int echoDL,
    int trigL,int echoL)
{

    trigPin[0]=trigR;
    echoPin[0]=echoR;

    trigPin[1]=trigDR;
    echoPin[1]=echoDR;

    trigPin[2]=trigM;
    echoPin[2]=echoM;

    trigPin[3]=trigDL;
    echoPin[3]=echoDL;

    trigPin[4]=trigL;
    echoPin[4]=echoL;

}

void Sonar::begin()
{

    for(int i=0;i<5;i++)
    {
        pinMode(trigPin[i],OUTPUT);
        pinMode(echoPin[i],INPUT);
    }

}

int Sonar::readSensor(int trig,int echo)
{

    digitalWrite(trig,LOW);
    delayMicroseconds(2);

    digitalWrite(trig,HIGH);
    delayMicroseconds(10);

    digitalWrite(trig,LOW);

    long duration=pulseIn(echo,HIGH,25000);

    if(duration==0)
        return 999;

    return duration*0.034/2;

}

void Sonar::scan()
{

    for(int i=0;i<5;i++)
    {
        distance[i]=readSensor(trigPin[i],echoPin[i]);

        delayMicroseconds(50);
    }

}

int Sonar::getDistance(uint8_t index)
{

    return distance[index];

}

int* Sonar::getArray()
{

    return distance;

}