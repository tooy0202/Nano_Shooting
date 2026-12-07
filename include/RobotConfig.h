#pragma once
#include "vex.h"

extern vex::brain Brain;

extern vex::inertial BrainInertial;
extern vex::controller Controller;

extern vex::motor_group DrivetrainLeft;
extern vex::motor_group DrivetrainRight;
extern vex::motor Arm;
extern vex::motor shoot;
extern vex::pneumatic hand;
extern vex::touchled LED;
extern vex::distance sen;
extern vex::distance senFont;

void vexcodeInit();
void setVelocityDrivetrain(double D_left, double D_right);
void Stop_And_SetStop_Drivetrain(vex::brakeType mode);