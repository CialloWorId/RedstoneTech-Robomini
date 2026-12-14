#ifndef __SERVO_H__
#define __SERVO_H__

class Servo
{
public:
    Servo();

private:
    float angleJoint1;
    float angleJoint2;
    float angleJoint3;
    bool claw;
};

#endif