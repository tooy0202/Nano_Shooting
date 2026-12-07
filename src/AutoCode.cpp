#include "vex.h"
#include "RobotConfig.h"
#include "HandArmAction.h"
#include "Drive.h"

using namespace vex;

double disfrontMM = 0.0;

bool ff = false;
bool reload_Now, grab_Now = false;
bool shoot_Now = false;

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
    LED.setColor(yellow);
    // setVelocityDrivetrain(100, 100);
    // DrivetrainLeft.spin(reverse);
    // DrivetrainRight.spin(reverse);
    // //
    // wait(0.1, sec);
    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);
    // if (shoot_Now)
    // {
    //     setVelocityDrivetrain(100, 100);
    //     DrivetrainLeft.spin(reverse);
    //     DrivetrainRight.spin(reverse);
    // }
    // else
    // {
        setVelocityDrivetrain(100, 100);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
    // }
    // ========= set up start slow ===============
    const double startDis = 400.0;
    const double stopDis = 80.0;

    const double minSpeed = 20.0;
    const double maxSpeed = 100.0;
    // ===========================================
    wait(0.15, sec);
    setVelocityDrivetrain(100, 100);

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
    // Stop_And_SetStop_Drivetrain(hold);
    // wait(0.1, sec);
    Stop_And_SetStop_Drivetrain(coast);
    // wait(0.35, sec);
    // ============== ชิดคาน ================
    setVelocityDrivetrain(40, 100);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(reverse);
    wait(0.3, sec);
    while (fabs(DrivetrainLeft.velocity(pct)) > 0 && fabs(DrivetrainRight.velocity(pct)) > 0)
    {
        /* code */
        wait(20, msec);
    }
    // ============== shoot ===================
    Shootf();
    // ============== endshoot ====================
    setVelocityDrivetrain(100, 100);
    if (shoot_Now)
    {
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(forward);
        wait(0.1, sec);
    }
    else
    {
        DrivetrainLeft.spin(forward);
        DrivetrainRight.spin(forward);
    }
    wait(0.2, sec);
    // Stop_And_SetStop_Drivetrain(brake);
    Stop_And_SetStop_Drivetrain(coast);
    LED.setColor(black);
    // ============== end ==================
    Drive = true;
}

void shootAutoNOpp()
{
    LED.setColor(blue);
    shoot_Now = true;
    while (disfrontMM > 380)
    {
        /* code */
        wait(5, msec);
    }
    LED.setColor(red);
    Drive = false;
    wait(0.1, sec);
    Stop_And_SetStop_Drivetrain(coast);
    wait(0.15, sec);
    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);
    setVelocityDrivetrain(15, 15);
    DrivetrainLeft.spin(forward);
    DrivetrainRight.spin(forward);
    wait(0.2, sec);
    while (disfrontMM > 140)
    {
        wait(5, msec);
    }
    GrabNow();
    wait(0.1, sec);
    setVelocityDrivetrain(30, 40);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(reverse);
    wait(0.1, sec);
    goShoot();
    shoot_Now = false;
    LED.setColor(black);
    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);
    Stop_And_SetStop_Drivetrain(coast);
    Drive = true;
}

int distanceDisFront()
{
    while (true)
    {
        disfrontMM = senFont.objectDistance(mm);
        wait(5, msec);
    }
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

void Start()
{
    if (!ff)
    {
        Drive = false;
        Brain.Timer.reset();
        wait(0.1, seconds);
        setVelocityDrivetrain(25, 25);
        grab_Now = true;
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
        wait(0.8, seconds);
        Shootf();
        Drive = true;
        ff = true;
    }
}