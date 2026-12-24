/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       tooy0                                                     */
/*    Created:      6/9/2026, 4:58:06 PM                                      */
/*    Description:  IQ2 project                                               */
/*                                                                            */
/*----------------------------------------------------------------------------*/
#include "vex.h"
#include "RobotConfig.h"
#include "Drive.h"
#include "HandArmAction.h"
#include "AutoCode.h"

using namespace vex;

int TimeLimit()
{
    while (true)
    {
        if (ff)
        {
<<<<<<< HEAD
            if (Brain.Timer.value() > 60)
=======
            if (Brain.Timer.value() > 999)
>>>>>>> c69340eebf257b71a9d09f5cacb961caa3f7ac67
            {
                Brain.programStop();
            }
        }
        wait(20, msec);
    }
    return 0;
}

int main()
{
    // start config
    vexcodeInit();

    // ============= start robot ================
    // setup
    hand.retract(cylinder2);
    hand.pumpOn();
    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);
    Arm.setMaxTorque(100.0, percent);
    Arm.setVelocity(100.0, percent);
    hand.retract(cylinder1);
    Arm.spin(forward);
    wait(1, seconds);
    Arm.setMaxTorque(5.0, percent);
    Arm.setStopping(hold);
    Arm.stop();
    wait(0.5, seconds);
    Arm.setPosition(0.0, degrees);
    LED.setColor(yellow);
    // goShoot();
    // ========= Reload ============
    shoot.setVelocity(127, pct);
    shoot.setMaxTorque(127, pct);
    shoot.spin(forward);
    wait(0.2, sec);
    reload_Now = true;
    wait(1, seconds);
    shoot.stop(coast);
    Arm.spin(reverse);
    wait(0.5, seconds);
    Arm.stop(brake);
    // =============================
    // reload_Now = false;

    // ============== action ==================
    // event Button
    Controller.ButtonFUp.pressed(GrabNow);
    Controller.ButtonEDown.pressed(Shootf);
    // Controller.ButtonRUp.pressed(goShoot);
    Controller.ButtonLUp.pressed(Start);
    // Controller.ButtonRDown.pressed(shootAutoNOpp);
    // Controller.ButtonLDown.pressed(turn_auto);
    Controller.ButtonLDown.pressed(RequestTurnAuto);
    Controller.ButtonRUp.pressed(RequestGoShoot);
    Controller.ButtonRDown.pressed(RequestShootAutoNOpp);
    Controller.ButtonEUp.pressed(ShootFar);
    // task
    vex::task driveTask(drive);
    vex::task reloadAuto(AutoReload);
    vex::task Grab(AutoGrab);
    vex::task timeLimit(TimeLimit);
    vex::task disfront(distanceDisFront);
    vex::task autoActionTask(AutoActionTask);
}