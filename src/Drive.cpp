#include "vex.h"
#include "RobotConfig.h"
#include "Drive.h"
#include "AutoCode.h"

using namespace vex;

double turn = 0;
bool Drive = true;

int drive()
{
    while (true)
    {
        if (Drive)
        {
            turn = ((Controller.AxisB.position() * Controller.AxisB.position()) *
                    (Controller.AxisB.position() * 0.0001)) *
                   0.8;

            double speedLeft = ((Controller.AxisA.position() * Controller.AxisA.position()) *
                                (Controller.AxisA.position() * 0.0001)) +
                               turn;
            double speedRight = ((Controller.AxisA.position() * Controller.AxisA.position()) *
                                 (Controller.AxisA.position() * 0.0001)) -
                                turn;

            if (abs(Controller.AxisA.position()) >= 5 ||
                abs(Controller.AxisB.position()) >= 5)
            {
                DrivetrainLeft.spin(forward, speedLeft * 1, pct);
                DrivetrainRight.spin(forward, speedRight * 1, pct);
            }
            else
            {
                DrivetrainLeft.stop();
                DrivetrainRight.stop();
            }
        }
        task::sleep(10);
    }
    return 0;
}