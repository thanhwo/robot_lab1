#ifndef NAVIGATION_H
#define NAVIGATION_H

#include <Arduino.h>
#include "RobotTypes.h"

class Navigation
{
public:

    Navigation(
        float kp,
        float ki,
        float kd,
        float minPWM,
        float maxPWM,
        float goalTolerance
    );

    void setPose(const RobotPose &pose);

    void setDt(float dt);

    bool moveToGoal(
        float goalX,
        float goalY,
        int &pwmLeft,
        int &pwmRight,
        RobotState &state
    );

    void resetPID();

    float getDistanceToGoal() const;
    float getTargetHeading() const;
    float getHeadingError() const;
    float getCorrection() const;

private:

    RobotPose pose;

    float kp;
    float ki;
    float kd;

    float minPWM;
    float maxPWM;
    float goalTolerance;

    float dt;

    float integral;
    float previousError;

    float distanceToGoal;
    float targetHeading;
    float headingError;
    float correction;

    float normalizeAngle(float angle);
};

#endif