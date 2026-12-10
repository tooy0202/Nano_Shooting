#include "vex.h"
#include "RobotConfig.h"
#include "Drive.h"
#include "AutoCode.h"

using namespace vex;

double PowerTurn = 0;
double MaxTurn = 1;
double Maxspeed = 1;
bool Drive = true;

int drive()
{
    while (true)
    {
        if (Drive)
        {
            // =========================
            // AxisA + AxisB : ขับปกติ
            // =========================
            PowerTurn = ((Controller.AxisB.position() *
                          Controller.AxisB.position()) *
                         (Controller.AxisB.position() * 0.0001)) *
                        MaxTurn;

            double speedLeft =
                (((Controller.AxisA.position() *
                   Controller.AxisA.position()) *
                  (Controller.AxisA.position() * 0.0001)) +
                 PowerTurn) *
                Maxspeed;

            double speedRight =
                (((Controller.AxisA.position() *
                   Controller.AxisA.position()) *
                  (Controller.AxisA.position() * 0.0001)) -
                 PowerTurn) *
                Maxspeed;

            if (abs(Controller.AxisA.position()) >= 5 ||
                abs(Controller.AxisB.position()) >= 5)
            {
                DrivetrainLeft.spin(forward, speedLeft, pct);
                DrivetrainRight.spin(forward, speedRight, pct);
            }
            else
            {
                DrivetrainLeft.setStopping(coast);
                DrivetrainRight.setStopping(coast);
                DrivetrainLeft.stop();
                DrivetrainRight.stop();
            }
        }
        task::sleep(10);
    }

    return 0;
}