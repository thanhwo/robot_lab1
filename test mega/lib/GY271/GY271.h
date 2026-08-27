#ifndef GY271_H
#define GY271_H

#include <Arduino.h>
#include <Wire.h>
#include <QMC5883LCompass.h>

class GY271
{
private:
    QMC5883LCompass compass;   // <-- THÊM DÒNG NÀY

    float offsetX;
    float offsetY;

    float scaleX;
    float scaleY;

    float alpha;

    float initialHeading;
    float filteredAngle;

    float normalizeAngle(float angle);

public:
    GY271(float offX,
          float offY,
          float sclX,
          float sclY,
          float filterAlpha);

    void begin();

    float getHeading();

    float getAngle();

    float getFilteredAngle();
};

#endif