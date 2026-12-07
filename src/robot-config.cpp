#include "vex.h"
#include "RobotConfig.h"

using namespace vex;

vex::brain Brain;

inertial BrainInertial = inertial();
controller Controller = controller();

motor DrivetrainLeft1 = motor(PORT1, false);
motor DrivetrainLeft2 = motor(PORT7, false);
motor_group DrivetrainLeft = motor_group(
    DrivetrainLeft1,
    DrivetrainLeft2
);

motor DrivetrainRight1 = motor(PORT6, true);
motor DrivetrainRight2 = motor(PORT12, true);
motor_group DrivetrainRight = motor_group(
    DrivetrainRight1,
    DrivetrainRight2
);

motor Arm = motor(PORT3, false);

motor shoot = motor(PORT9, true);

pneumatic hand = pneumatic(PORT10);

touchled LED = touchled(PORT4);

distance sen = distance(PORT2);

distance senFont = distance(PORT5);

void initializeRandomSeed()
{
    wait(100, msec);

    double xAxis = BrainInertial.acceleration(xaxis) * 1000;
    double yAxis = BrainInertial.acceleration(yaxis) * 1000;
    double zAxis = BrainInertial.acceleration(zaxis) * 1000;

    int seed = int(xAxis + yAxis + zAxis);

    srand(seed);
}

void vexcodeInit()
{
    initializeRandomSeed();
}

void setVelocityDrivetrain(double D_left, double D_right){
    DrivetrainLeft.setVelocity(D_left, pct);
    DrivetrainRight.setVelocity(D_right, pct);
}

void Stop_And_SetStop_Drivetrain(vex::brakeType mode)
{
    DrivetrainLeft.setStopping(mode);
    DrivetrainRight.setStopping(mode);
    DrivetrainLeft.stop();
    DrivetrainRight.stop();
}