#include "vex.h"
#include "RobotConfig.h"
#include "HandArmAction.h"
#include "Drive.h"
#include "AutoCode.h"

using namespace vex;

void GrabNow(){
    grab_Now = true;
}

void Grab()
{
    hand.extend(cylinder1);
    Arm.setMaxTorque(100, pct);
    Arm.setVelocity(100, pct);
    wait(0.15, seconds);
    Arm.spin(reverse);
    wait(0.2, seconds);
    while (fabs(Arm.position(degrees)) < 150)
    {
        // wait
    }
    int WaitTime = 0;
    while (fabs(Arm.velocity(pct)) > 5 && WaitTime <= 240)
    {
        // wait
        WaitTime += 10;
        wait(10, msec);
    }
    //Arm.stop(coast);
    hand.retract(cylinder1);
    wait(0.2, seconds);
    Arm.spin(forward);
    wait(0.2, seconds);
    // while (fabs(Arm.position(degrees)) < 20)
    // {
    //     // wait
    // }
    WaitTime = 0;
    while (fabs(Arm.velocity(pct)) > 5 && WaitTime <= 450)
    {
        // wait
        WaitTime += 10;
        wait(10, msec);
    }
    wait(50, msec);
    Arm.setMaxTorque(5, pct);
    Arm.setStopping(hold);
    Arm.stop();
}