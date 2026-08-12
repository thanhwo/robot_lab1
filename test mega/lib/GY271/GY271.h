#ifndef GY271_H
#define GY271_H

#include <Arduino.h>
#include <Wire.h>
#include <QMC5883LCompass.h>

class GY271
{
private:
    QMC5883LCompass compass;

    float offsetX;
    float offsetY;
    float scaleX;
    float scaleY;

    float initialHeading;
    float filteredAngle;

    float alpha;

    float getHeading();
    float normalizeAngle(float angle);

public:
    GY271(float offX,
          float offY,
          float sclX,
          float sclY,
          float filterAlpha = 0.1);

    void begin();

    float getAngle();

    float getFilteredAngle();

    void resetHeading();
};

#endif