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

    initialHeading = -3.12f;
    filteredAngle = 0.0f;
}

void GY271::begin()
{
    Wire.begin();

    compass.init();

    delay(500);

}

float GY271::getHeading()
{
    compass.read();

    float x = compass.getX();
    float y = compass.getY();

    // Calibration
    x = (x - offsetX) * scaleX;
    y = (y - offsetY) * scaleY;

    float heading = atan2(y, x);

    // if (heading < 0.0f)
    //     heading += 360.0f;

    return heading;
}

float GY271::normalizeAngle(float angle)
{
    while (angle > 3.14f)
        angle -= 6.28f;

    while (angle < -3.14f)
        angle += 6.28f;

    return angle;
}

float GY271::getAngle()
{
    float heading = getHeading();

    float angle = heading - initialHeading;

    return normalizeAngle(angle);
}

float GY271::getFilteredAngle()
{
    float angle = getAngle();

    // Sai số góc luôn nằm trong [-180, 180]
    float error = normalizeAngle(angle - filteredAngle);

    filteredAngle += alpha * error;

    filteredAngle = normalizeAngle(filteredAngle);

    return filteredAngle;
}