#include "vex.h"
#include "RobotConfig.h"
#include "HandArmAction.h"
#include "Drive.h"

using namespace vex;

bool ff = false;
bool reload_Now, grab_Now = false;

void Reload()
{
    shoot.setVelocity(127, pct);
    shoot.setMaxTorque(127, pct);
    shoot.setStopping(brake);
    shoot.spin(reverse);
    wait(0.2, sec);
    while (fabs(shoot.velocity(pct)) > 0)
    {
        wait(5, msec);
    }
    // wait(100, msec);
    shoot.stop();
    // shoot.spin(reverse);
    // wait(200, msec);
    // shoot.stop();
}

void Start()
{
    if (!ff)
    {
        Drive = false;
        Brain.Timer.reset();
        wait(0.2, seconds);
        DrivetrainLeft.setVelocity(100.0, percent);
        DrivetrainRight.setVelocity(100.0, percent);
        DrivetrainLeft.spinFor(reverse, 80, degrees, false);
        DrivetrainRight.spinFor(forward, 80, degrees, true);
        wait(0.15, seconds);
        Drive = true;
        ff = true;
    }
}

void Shootf()
{
    shoot.setVelocity(127, pct);
    shoot.setMaxTorque(127, pct);
    shoot.spin(forward);
    wait(0.2, sec);
    reload_Now = true;
}

void goShoot()
{
    Drive = false;
    wait(0.1, sec);
    //
    setVelocityDrivetrain(100, 100);
    DrivetrainLeft.spin(forward);
    DrivetrainRight.spin(reverse);
    // ========= set up start slow ===============
    const double startDis = 500.0;
    const double stopDis = 80.0;

    const double minSpeed = 20.0;
    const double maxSpeed = 100.0;
    // ===========================================
    wait(0.1, sec);

    // ===========================================
    // Start Smoothstep Loop
    // ===========================================
    while (true)
    {
        double Dis_GoShoot = sen.objectDistance(mm);

        // ถึงระยะเป้าหมายแล้วออกจาก Loop
        if (Dis_GoShoot <= stopDis)
            break;

        // Normalize ระยะ
        double t = (Dis_GoShoot - stopDis) /
                   (startDis - stopDis);

        if (t > 1.0)
            t = 1.0;

        if (t < 0.0)
            t = 0.0;

        // Smoothstep
        double smooth = t * t * (3.0 - 2.0 * t);

        // คำนวณความเร็วหลัก
        double currentSpeed = minSpeed + (maxSpeed - minSpeed) * smooth;

        // ปรับความเร็วซ้ายและขวา
        double leftSpeed = currentSpeed;
        double rightSpeed = currentSpeed;

        // จำกัดความเร็ว
        if (leftSpeed < 0)
            leftSpeed = 0;

        if (rightSpeed > 127)
            rightSpeed = 127;

        // สั่งความเร็ว
        setVelocityDrivetrain(leftSpeed, rightSpeed);

        // สั่งถอยหลัง
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);

        wait(10, msec);
    }
    // exit loop
    Stop_And_SetStop_Drivetrain(hold);
    // wait(0.1, sec);
    // Stop_And_SetStop_Drivetrain(coast);
    // wait(0.35, sec);
    // ============== ชิดคาน ================
    setVelocityDrivetrain(100, 100);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(reverse);
    wait(0.3, sec);
    // ============== shoot ===================

    Shootf();
    DrivetrainLeft.spin(forward);
    DrivetrainRight.spin(forward);
    wait(0.1, sec);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(forward);
    wait(0.2, sec);
    Stop_And_SetStop_Drivetrain(brake);
    wait(0.1, sec);
    Stop_And_SetStop_Drivetrain(coast);
    // ============== end ==================
    Drive = true;
}

int AutoReload()
{
    while (true)
    {
        if (reload_Now)
        {
            Reload();
            reload_Now = !reload_Now;
        }
        wait(20, msec);
    }
    return 0;
}

int AutoGrab()
{
    while (true)
    {
        if (grab_Now)
        {
            Grab();
            grab_Now = !grab_Now;
        }
        wait(20, msec);
    }
    return 0;
}