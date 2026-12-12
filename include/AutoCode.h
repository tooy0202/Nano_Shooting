#pragma once

void setVelocityDrivetrain(double D_left, double D_right);
void Stop_And_SetStop_Drivetrain(vex::brakeType mode);
void Start();
void Shootf();
void goShoot();
void shootAutoNOpp();
int distanceDisFront();
int AutoReload();
int AutoGrab();

extern bool ff; 
extern bool reload_Now, grab_Now;
