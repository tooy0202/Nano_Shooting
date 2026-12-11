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
    wait(75, msec);
    LED.setColor(yellow);
    if (!shoot_Now)
    {
        Stop_And_SetStop_Drivetrain(brake);
        setVelocityDrivetrain(50, 100);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
        wait(250, msec);
    }
    else
    {
        setVelocityDrivetrain(80, 100);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
        wait(150, msec);
    }
    // setVelocityDrivetrain(100, 100);
    // DrivetrainLeft.spin(reverse);
    // DrivetrainRight.spin(reverse);
    // //
    // wait(0.1, sec);
    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);
    setVelocityDrivetrain(100, 100);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(reverse);
    // ========= set up start slow ===============
    const double startDis = 400.0;
    const double stopDis = 80.0;

    const double minSpeed = 20.0;
    const double maxSpeed = 100.0;
    // ===========================================
    // wait(0.15, sec);
    // setVelocityDrivetrain(90, 100);

    // ===========================================
    // Start Smoothstep Loop
    // ===========================================
    double Dis_GoShoot = sen.objectDistance(mm);

    while (true)
    {
        Dis_GoShoot = sen.objectDistance(mm);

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
    // ============== ชิดคาน ================
    // setVelocityDrivetrain(70, 80);
    // DrivetrainLeft.spin(reverse);
    // DrivetrainRight.spin(reverse);
    // wait(0.2, sec);
    while (fabs(DrivetrainLeft.velocity(pct)) > 0 && fabs(DrivetrainRight.velocity(pct)) > 0)
    {
        /* code */
        wait(20, msec);
    }
    // ============== shoot ===================
    Shootf();
    // ============== endshoot ====================
    setVelocityDrivetrain(100, 100);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(forward);
    wait(0.3, sec);
    // Stop_And_SetStop_Drivetrain(brake);
    Stop_And_SetStop_Drivetrain(coast);
    LED.setColor(black);
    // ============== end ==================
    Drive = true;
}

// void shootAutoNOpp()
// {
//     LED.setColor(blue);
//     shoot_Now = true;
//     while (disfrontMM > 380)
//     {
//         /* code */
//         wait(5, msec);
//     }
//     LED.setColor(red);
//     Drive = false;
//     wait(0.1, sec);
//     Stop_And_SetStop_Drivetrain(coast);
//     wait(0.15, sec);
//     DrivetrainLeft.setMaxTorque(100, pct);
//     DrivetrainRight.setMaxTorque(100, pct);
//     setVelocityDrivetrain(15, 15);
//     DrivetrainLeft.spin(forward);
//     DrivetrainRight.spin(forward);
//     wait(0.2, sec);
//     while (disfrontMM > 140)
//     {
//         wait(5, msec);
//     }
//     GrabNow();
//     wait(0.1, sec);
//     setVelocityDrivetrain(30, 40);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(reverse);
//     wait(0.1, sec);
//     goShoot();
//     shoot_Now = false;
//     LED.setColor(black);
//     DrivetrainLeft.setMaxTorque(100, pct);
//     DrivetrainRight.setMaxTorque(100, pct);
//     Stop_And_SetStop_Drivetrain(coast);
//     Drive = true;
// }

void shootAutoNOpp()
{
    const double takeoverMM = 315.0;
    const double slowMM = 268.0;
    // const double grabMM = 200.0;
    const double fastSpeed = 20.0;
    // const double grabSpeed = 24.5;

    LED.setColor(blue);
    shoot_Now = true;

    // คนขับพาหุ่นเข้ามาจนถึงระยะที่ระบบออโต้รับช่วง
    while (disfrontMM > takeoverMM)
    {
        wait(5, msec);
    }

    LED.setColor(red);
    Drive = false;
    wait(70, msec); // ลูปขับมือทำงานทุก 10 ms
    Stop_And_SetStop_Drivetrain(coast);
    wait(80, msec);

    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);

    // เร่งเฉพาะตอนที่ยังอยู่ห่างจากลูก
    if (disfrontMM > slowMM)
    {
        setVelocityDrivetrain(fastSpeed, fastSpeed);
        DrivetrainLeft.spin(forward);
        DrivetrainRight.spin(forward);

        while (disfrontMM > slowMM)
        {
            wait(4, msec);
        }
        LED.setColor(green);
    }

    // // เข้าช่วงจับด้วยความเร็วเดิม
    // if (disfrontMM > grabMM)
    // {
    //     setVelocityDrivetrain(grabSpeed, grabSpeed);
    //     DrivetrainLeft.spin(forward);
    //     DrivetrainRight.spin(forward);

    //     while (disfrontMM > grabMM)
    //     {
    //         wait(3, msec);
    //     }
    //     LED.setColor(purple);
    // }

    GrabNow();
    // wait(100, msec);
    Stop_And_SetStop_Drivetrain(brake);
    setVelocityDrivetrain(0, 50);
    // DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(reverse);
    wait(100, msec);

    goShoot();

    shoot_Now = false;
    LED.setColor(black);
    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);
    // Stop_And_SetStop_Drivetrain(coast);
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