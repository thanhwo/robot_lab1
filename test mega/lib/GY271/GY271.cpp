#include "GY271.h"

GY271::GY271(float offX,
             float offY,
             float sclX,
             float sclY,
             float filterAlpha)
{
    offsetX = offX;
    offsetY = offY;

    scaleX = sclX;
    scaleY = sclY;

    alpha = filterAlpha;

    initialHeading = 0;
    filteredAngle = 0;
}

void GY271::begin()
{
    Wire.begin();

    compass.init();

    delay(500);

    resetHeading();
}

void GY271::resetHeading()
{
    float sumX = 0;
    float sumY = 0;

    for (int i = 0; i < 20; i++)
    {
        float h = getHeading() * PI / 180.0;

        sumX += cos(h);
        sumY += sin(h);

        delay(20);
    }

    initialHeading = atan2(sumY, sumX) * 180.0 / PI;

    if (initialHeading < 0)
        initialHeading += 360;

    filteredAngle = 0;

    Serial.print("Initial Heading = ");
    Serial.println(initialHeading);
}

float GY271::getHeading()
{
    compass.read();

    float x = compass.getX();
    float y = compass.getY();

    x = (x - offsetX) * scaleX;
    y = (y - offsetY) * scaleY;

    float heading = atan2(y, x) * 180.0 / PI;

    if (heading < 0)
        heading += 360;

    return heading;
}

float GY271::normalizeAngle(float angle)
{
    while (angle > 180)
        angle -= 360;

    while (angle < -180)
        angle += 360;

    return angle;
}

float GY271::getAngle()
{
    float heading = getHeading();

    return normalizeAngle(heading - initialHeading);
}

float GY271::getFilteredAngle()
{
    filteredAngle += alpha * (getAngle() - filteredAngle);

    return filteredAngle;
}