#include "Navigation.h"

Navigation::Navigation(
    float kp,
    float ki,
    float kd,
    float minPWM,
    float maxPWM,
    float goalTolerance
)
{
    this->kp = kp;
    this->ki = ki;
    this->kd = kd;

    this->minPWM = minPWM;
    this->maxPWM = maxPWM;

    this->goalTolerance = goalTolerance;

    pose.x = 0.0f;
    pose.y = 0.0f;
    pose.heading = 0.0f;

    dt = 0.01f;

    integral = 0.0f;
    previousError = 0.0f;

    distanceToGoal = 0.0f;
    targetHeading = 0.0f;
    headingError = 0.0f;
    correction = 0.0f;
}

void Navigation::setPose(const RobotPose &newPose)
{
    pose = newPose;
}

void Navigation::setDt(float newDt)
{
    if (newDt > 0.0f && newDt <= 0.1f)
    {
        dt = newDt;
    }
    else
    {
        dt = 0.01f;
    }
}

bool Navigation::moveToGoal(
    float goalX,
    float goalY,
    int &pwmLeft,
    int &pwmRight,
    RobotState &state
)
{
    // =========================================================
    // 1. VECTOR ROBOT -> GOAL
    // =========================================================

    float dx = goalX - pose.x;
    float dy = goalY - pose.y;


    // =========================================================
    // 2. KHOẢNG CÁCH TỚI GOAL
    // =========================================================

    distanceToGoal = sqrt(
        dx * dx +
        dy * dy
    );


    // =========================================================
    // 3. KIỂM TRA ĐÃ TỚI GOAL
    // =========================================================

    if (distanceToGoal <= goalTolerance)
    {
        pwmLeft = 0;
        pwmRight = 0;

        state = STOP;

        resetPID();

        return true;
    }


    // =========================================================
    // 4. HEADING MỤC TIÊU
    // =========================================================

    targetHeading = atan2(dy, dx);

    targetHeading =
        normalizeAngle(targetHeading);


    // =========================================================
    // 5. SAI SỐ HEADING
    // =========================================================

    headingError =
        normalizeAngle(
            targetHeading -
            pose.heading
        );


    // =========================================================
    // 6. INTEGRAL
    // =========================================================

    integral +=
        headingError * dt;


    // =========================================================
    // 7. ANTI WIND-UP
    // =========================================================

    integral = constrain(
        integral,
        -100.0f,
        100.0f
    );


    // =========================================================
    // 8. DERIVATIVE
    // =========================================================

    float derivative = 0.0f;

    if (dt > 0.0f)
    {
        derivative =
            (headingError - previousError)
            / dt;
    }


    // =========================================================
    // 9. PID
    // =========================================================

    correction =
        kp * headingError +
        ki * integral +
        kd * derivative;


    previousError =
        headingError;


    // =========================================================
    // 10. GIỚI HẠN CORRECTION
    // =========================================================

    correction =
        constrain(
            correction,
            -100.0f,
            100.0f
        );


    // =========================================================
    // 11. BASE PWM THEO KHOẢNG CÁCH
    // =========================================================

    int basePWM =
        minPWM +
        (int)(20.0f * distanceToGoal);


    basePWM =
        constrain(
            basePWM,
            minPWM,
            maxPWM
        );


    // =========================================================
    // 12. TÍNH PWM 2 BÁNH
    // =========================================================

    int rawPWMLeft =
        (int)(basePWM - correction);

    int rawPWMRight =
        (int)(basePWM + correction);


    // =========================================================
    // 13. GIỚI HẠN PWM
    // =========================================================

    rawPWMLeft =
        constrain(
            rawPWMLeft,
            -(int)maxPWM,
            (int)maxPWM
        );

    rawPWMRight =
        constrain(
            rawPWMRight,
            -(int)maxPWM,
            (int)maxPWM
        );


    // =========================================================
    // 14. OUTPUT
    // =========================================================

    pwmLeft = rawPWMLeft;
    pwmRight = rawPWMRight;

    state = GO_FORWARD;


    return false;
}

float Navigation::normalizeAngle(float angle)
{
    while (angle > PI)
    {
        angle -= TWO_PI;
    }

    while (angle < -PI)
    {
        angle += TWO_PI;
    }

    return angle;
}

void Navigation::resetPID()
{
    integral = 0.0f;
    previousError = 0.0f;
    correction = 0.0f;
}

float Navigation::getDistanceToGoal() const
{
    return distanceToGoal;
}

float Navigation::getTargetHeading() const
{
    return targetHeading;
}

float Navigation::getHeadingError() const
{
    return headingError;
}

float Navigation::getCorrection() const
{
    return correction;
}