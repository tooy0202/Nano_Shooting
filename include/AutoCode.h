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
void ShootFar();
void turn_auto();
void L4();
void RequestShootAutoNOpp();
void RequestGoShoot();
void RequestTurnAuto();
int AutoActionTask();

extern bool ff; 
extern bool reload_Now, grab_Now;
