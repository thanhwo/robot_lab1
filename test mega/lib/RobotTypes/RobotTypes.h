#ifndef ROBOT_TYPES_H
#define ROBOT_TYPES_H

struct RobotPose
{
    float x;        // m
    float y;        // m
    float heading;  // radian
};

enum RobotState
{
    GO_FORWARD = 0,
    TURN_LEFT  = 1,
    TURN_RIGHT = 2,
    STOP       = 3,
    BACKWARD   = 4
};

#endif