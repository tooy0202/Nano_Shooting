#include "vex.h"
#include "RobotConfig.h"
#include "HandArmAction.h"
#include "Drive.h"
#include <atomic>

using namespace vex;

double disfrontMM = 0.0;

bool ff = false;
bool reload_Now, grab_Now = false;
bool shoot_Now = false;

std::atomic<bool> I_To_Turn{false};
static std::atomic<bool> autoNoppRequested{false};
static std::atomic<bool> goShootRequested{false};

void RequestShootAutoNOpp()
{
    autoNoppRequested.store(true);
}

void RequestGoShoot()
{
    goShootRequested.store(true);
}

void RequestTurnAuto()
{
    I_To_Turn.store(true);
}

bool I_am_shoot_now = false;
int turn_num = 0;
int countBBinload = 0;

void setVelocityDrivetrain(double D_left, double D_right)
{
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

void turn_auto()
{
    LED.setColor(blue_violet);
    if (I_am_shoot_now)
    {
        I_To_Turn = true;
    }
    else
    {
        Drive = false;
        wait(70, msec);
        if (turn_num == 0)
        {
            DrivetrainLeft.setVelocity(100, pct);
            DrivetrainRight.setVelocity(100, pct);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(reverse);
            wait(153, msec);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(forward);
            wait(0.52, sec);
        }
        else if (turn_num == 1)
        {
            DrivetrainLeft.setVelocity(100, pct);
            DrivetrainRight.setVelocity(100, pct);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(reverse);
            wait(175, msec);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(forward);
            wait(0.6, sec);
            // DrivetrainLeft.spin(forward);
            // DrivetrainRight.spin(reverse);
            // wait(150, msec);
        }
        else
        {
            DrivetrainLeft.setVelocity(100, pct);
            DrivetrainRight.setVelocity(100, pct);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(reverse);
            wait(170, msec);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(forward);
            wait(1, sec);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(reverse);
            wait(170, msec);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(forward);
            wait(170, msec);
        }
        LED.setColor(black);
        turn_num = turn_num + 1;
        Drive = true;
    }
}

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

void L4()
{
    shoot.spin(forward);
    wait(0.2, sec);

    shoot.setVelocity(127, pct);
    shoot.setMaxTorque(127, pct);
    shoot.spinFor(reverse, 625, degrees, false);
    // reload_Now = true;
}

void goShoot()
{
    Drive = false;
    I_am_shoot_now = true;
    wait(75, msec);
    LED.setColor(yellow);
    double pwdOfauto = 1;
    // if (turn_num > 0)
    // {
    //     Stop_And_SetStop_Drivetrain(brake);
    //     // wait(0.2, sec);
    //     setVelocityDrivetrain(100, 100);
    //     DrivetrainLeft.spin(reverse);
    //     DrivetrainRight.spin(forward);
    //     wait(90, msec);
    // }
    if (!shoot_Now)
    {
        Stop_And_SetStop_Drivetrain(brake);
        setVelocityDrivetrain(40, 100);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
        wait(350, msec);
    }
    else
    {
        setVelocityDrivetrain(80, 100);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
        wait(200, msec);
        // pwdOfauto = 0.95;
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
    const double stopDis = 85.0;

    const double minSpeed = 20.0;
    const double maxSpeed = 100.0;
    // ===========================================
    // wait(0.15, sec);
    // setVelocityDrivetrain(90, 100);

    // ===========================================
    // Start Smoothstep Loop
    // ===========================================
    wait(10, msec);
    int counttime = 0;
    double Dis_GoShoot = sen.objectDistance(mm);
    while (true)
    {
        if (counttime >= 2000)
        {
            break;
        }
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
        setVelocityDrivetrain(leftSpeed * pwdOfauto, rightSpeed);

        // สั่งถอยหลัง
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);

        wait(10, msec);
        counttime += 10;
    }
    LED.setColor(green);
    // exit loop
    // ============== ชิดคาน ================
    setVelocityDrivetrain(100, 100);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(reverse);
    int leftStoppedCount = 0;
    int rightStoppedCount = 0;
    hand.extend(cylinder2);
    wait(0.1, sec);
    hand.retract(cylinder2);
    int timeOut = 0;
    while (leftStoppedCount < 2 ||
           rightStoppedCount < 2)
    {
        wait(20, msec);
        if (timeOut == 2000)
        {
            break;
        }
        if (leftStoppedCount < 3)
        {
            if (fabs(DrivetrainLeft.velocity(pct)) <= 1)
                ++leftStoppedCount;
            else
                leftStoppedCount = 0;

            if (leftStoppedCount == 3)
            {
                DrivetrainLeft.setStopping(brake);
                DrivetrainLeft.stop();
            }
        }

        if (rightStoppedCount < 2)
        {
            if (fabs(DrivetrainRight.velocity(pct)) <= 2)
                ++rightStoppedCount;
            else
                rightStoppedCount = 0;

            if (rightStoppedCount == 2)
            {
                DrivetrainRight.setStopping(brake);
                DrivetrainRight.stop();
            }
        }
        timeOut += 20;
    }
    setVelocityDrivetrain(100, 100);
    if (countBBinload > 4)
    {
        if (countBBinload % 2 == 0)
        {         
            DrivetrainLeft.spin(reverse);
            DrivetrainRight.spin(reverse);
        }
        else
        {
            DrivetrainLeft.spin(reverse);
            DrivetrainRight.spin(reverse);
        }
    }
    else
    {
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
    }
    countBBinload = countBBinload + 1;
    // ============== shoot ====================

    // wait(70, msec);
    DrivetrainLeft.stop();
    Shootf();
    Stop_And_SetStop_Drivetrain(brake);
    // ============== endshoot ====================
    if (countBBinload < 11)
    {
        if (!shoot_Now)
        {

            setVelocityDrivetrain(100, 100);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(forward);
            wait(0.1, sec);
            setVelocityDrivetrain(100, 100);
            DrivetrainLeft.spin(reverse);
            DrivetrainRight.spin(forward);
            wait(0.15, sec);
        }
        else
        {
            setVelocityDrivetrain(100, 100);
            DrivetrainLeft.spin(forward);
            DrivetrainRight.spin(forward);
            wait(0.2, sec);
            setVelocityDrivetrain(100, 100);
            DrivetrainLeft.spin(reverse);
            DrivetrainRight.spin(forward);
            wait(0.2, sec);
        }
    }
    if (I_To_Turn.exchange(false))
    {
        Stop_And_SetStop_Drivetrain(brake);
        wait(100, msec);
        I_am_shoot_now = false;
        turn_auto();
    }

    // Stop_And_SetStop_Drivetrain(brake);
    Stop_And_SetStop_Drivetrain(coast);
    LED.setColor(black);
    // ============== end ==================
    I_am_shoot_now = false;
    Drive = true;
}

// void goShoot2()
// {
//     LED.setColor(yellow);
//     double pwdOfauto = 1;
//     setVelocityDrivetrain(95, 100);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(reverse);
//     // wait(150, msec);

//     // setVelocityDrivetrain(100, 100);
//     // DrivetrainLeft.spin(reverse);
//     // DrivetrainRight.spin(reverse);
//     // //
//     // wait(0.1, sec);
//     DrivetrainLeft.setMaxTorque(100, pct);
//     DrivetrainRight.setMaxTorque(100, pct);
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(reverse);
//     // ========= set up start slow ===============
//     const double startDis = 400.0;
//     const double stopDis = 85.0;

//     const double minSpeed = 25.0;
//     const double maxSpeed = 100.0;
//     // ===========================================
//     // wait(0.15, sec);
//     // setVelocityDrivetrain(90, 100);

//     // ===========================================
//     // Start Smoothstep Loop
//     // ===========================================
//     double Dis_GoShoot = sen.objectDistance(mm);

//     while (true)
//     {
//         Dis_GoShoot = sen.objectDistance(mm);

//         // ถึงระยะเป้าหมายแล้วออกจาก Loop
//         if (Dis_GoShoot <= stopDis)
//             break;

//         // Normalize ระยะ
//         double t = (Dis_GoShoot - stopDis) /
//                    (startDis - stopDis);

//         if (t > 1.0)
//             t = 1.0;

//         if (t < 0.0)
//             t = 0.0;

//         // Smoothstep
//         double smooth = t * t * (3.0 - 2.0 * t);

//         // คำนวณความเร็วหลัก
//         double currentSpeed = minSpeed + (maxSpeed - minSpeed) * smooth;

//         // ปรับความเร็วซ้ายและขวา
//         double leftSpeed = currentSpeed;
//         double rightSpeed = currentSpeed;

//         // จำกัดความเร็ว
//         if (leftSpeed < 0)
//             leftSpeed = 0;

//         if (rightSpeed > 127)
//             rightSpeed = 127;

//         // สั่งความเร็ว
//         setVelocityDrivetrain(leftSpeed * pwdOfauto, rightSpeed);

//         // สั่งถอยหลัง
//         DrivetrainLeft.spin(reverse);
//         DrivetrainRight.spin(reverse);

//         wait(10, msec);
//     }
//     // exit loop
//     // ============== ชิดคาน ================
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(reverse);
//     int leftStoppedCount = 0;
//     int rightStoppedCount = 0;
//     wait(0.2, sec);
//     while (leftStoppedCount < 2 ||
//            rightStoppedCount < 2)
//     {
//         wait(20, msec);

//         if (leftStoppedCount < 2)
//         {
//             if (fabs(DrivetrainLeft.velocity(pct)) <= 1)
//                 ++leftStoppedCount;
//             else
//                 leftStoppedCount = 0;

//             if (leftStoppedCount == 2)
//             {
//                 DrivetrainLeft.setStopping(brake);
//                 DrivetrainLeft.stop();
//             }
//         }

//         if (rightStoppedCount < 2)
//         {
//             if (fabs(DrivetrainRight.velocity(pct)) <= 1)
//                 ++rightStoppedCount;
//             else
//                 rightStoppedCount = 0;

//             if (rightStoppedCount == 2)
//             {
//                 DrivetrainRight.setStopping(brake);
//                 DrivetrainRight.stop();
//             }
//         }
//     }
//     // setVelocityDrivetrain(100, 100);
//     // DrivetrainLeft.spin(reverse);
//     // DrivetrainRight.spin(reverse);
//     // ============== shoot ===================
//     Shootf();
//     // ============== endshoot ====================
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(forward);
//     DrivetrainRight.spin(forward);
//     wait(0.2, sec);
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(forward);
//     wait(0.1, sec);
//     // Stop_And_SetStop_Drivetrain(brake);
//     Stop_And_SetStop_Drivetrain(coast);
//     LED.setColor(black);
//     // ============== end ==================
// }

void shootAutoNOpp()
{

    /* code */

    const double takeoverMM = 315.0;
    const double slowMM = 240.0;
    // const double grabMM = 200.0;
    const double fastSpeed = 30.0;
    WaitTimeDef = 300;
    // const double grabSpeed = 24.5;
    int timeout = 0;

    LED.setColor(blue);
    shoot_Now = true;
    I_am_shoot_now = true;

    // คนขับพาหุ่นเข้ามาจนถึงระยะที่ระบบออโต้รับช่วง
    while (true)
    {
        if (timeout >= 200)
        {
            if (disfrontMM < takeoverMM)
            {
                break;
            }
        }
        timeout += 10;
        wait(10, msec);
    }

    LED.setColor(red);
    Drive = false;
    wait(70, msec); // ลูปขับมือทำงานทุก 10 ms
    Stop_And_SetStop_Drivetrain(coast);
    wait(50, msec);

    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);
    Arm.setMaxTorque(100, pct);
    Arm.setVelocity(100, pct);
    Arm.spin(forward);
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
    setVelocityDrivetrain(90, 100);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(reverse);
    wait(250, msec);

    goShoot();

    WaitTimeDef = 250;
    shoot_Now = false;
    LED.setColor(black);
    DrivetrainLeft.setMaxTorque(100, pct);
    DrivetrainRight.setMaxTorque(100, pct);
    // Stop_And_SetStop_Drivetrain(coast);

    Drive = true;
}

// void shootAutoNOpp()
// {
//     Drive = false;
//     wait(70, msec); // ลูปขับมือทำงานทุก 10 ms
//     Stop_And_SetStop_Drivetrain(coast);
//     // wait(80, msec);
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(forward);
//     DrivetrainRight.spin(forward);
//     wait(0.2, sec);
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(forward);
//     wait(0.1, sec);
//     for (int i = 0; i < 8; i++)
//     {
//         /* code */
//         DrivetrainLeft.setMaxTorque(100, pct);
//         DrivetrainRight.setMaxTorque(100, pct);
//         setVelocityDrivetrain(100, 100);
//         DrivetrainLeft.spin(forward);
//         DrivetrainRight.spin(forward);

//         const double takeoverMM = 325.0;
//         const double slowMM = 300.0;
//         // const double grabMM = 200.0;
//         const double fastSpeed = 20.0;
//         // const double grabSpeed = 24.5;

//         LED.setColor(blue);
//         shoot_Now = true;

//         // คนขับพาหุ่นเข้ามาจนถึงระยะที่ระบบออโต้รับช่วง
//         while (disfrontMM > takeoverMM)
//         {
//             wait(5, msec);
//         }

//         LED.setColor(red);
//         // Drive = false;
//         // wait(70, msec); // ลูปขับมือทำงานทุก 10 ms
//         // Stop_And_SetStop_Drivetrain(coast);
//         // wait(80, msec);

//         DrivetrainLeft.setMaxTorque(100, pct);
//         DrivetrainRight.setMaxTorque(100, pct);

//         // เร่งเฉพาะตอนที่ยังอยู่ห่างจากลูก
//         if (disfrontMM > slowMM)
//         {
//             setVelocityDrivetrain(fastSpeed, fastSpeed);
//             DrivetrainLeft.spin(forward);
//             DrivetrainRight.spin(forward);

//             while (disfrontMM > slowMM)
//             {
//                 wait(4, msec);
//             }
//             LED.setColor(green);
//         }

//         // // เข้าช่วงจับด้วยความเร็วเดิม
//         // if (disfrontMM > grabMM)
//         // {
//         //     setVelocityDrivetrain(grabSpeed, grabSpeed);
//         //     DrivetrainLeft.spin(forward);
//         //     DrivetrainRight.spin(forward);

//         //     while (disfrontMM > grabMM)
//         //     {
//         //         wait(3, msec);
//         //     }
//         //     LED.setColor(purple);
//         // }
//         DrivetrainLeft.setMaxTorque(100, pct);
//         DrivetrainRight.setMaxTorque(100, pct);
//         GrabNow();
//         // wait(500, msec);
//         Stop_And_SetStop_Drivetrain(brake);
//         setVelocityDrivetrain(100, 100);
//         DrivetrainLeft.spin(forward);
//         DrivetrainRight.spin(reverse);
//         wait(200, msec);
//         // Stop_And_SetStop_Drivetrain(brake);
//         goShoot2();

//         shoot_Now = false;
//         LED.setColor(black);
//         // Stop_And_SetStop_Drivetrain(coast);
//     }
//     Drive = true;
// }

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
        setVelocityDrivetrain(30, 30);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
        grab_Now = true;
        // DrivetrainLeft.spin(reverse);
        // DrivetrainRight.spin(forward);
        wait(0.35, seconds);
        // Stop_And_SetStop_Drivetrain(brake);
        // Arm.spin(forward);
        // DrivetrainRight.spinFor(forward, 40, deg);
        // Stop_And_SetStop_Drivetrain(brake);
        // Shootf();
        goShoot();
        // DrivetrainRight.spinFor(forward, 40, deg, false);
        // DrivetrainLeft.spinFor(reverse, 40, deg);

        Drive = true;
        ff = true;
    }
}

int AutoActionTask()
{
    while (true)
    {
        if (Drive)
        {
            if (I_To_Turn.exchange(false))
            {
                turn_auto();
            }
            else if (autoNoppRequested.exchange(false))
            {
                shootAutoNOpp();
            }
            else if (goShootRequested.exchange(false))
            {
                goShoot();
            }
        }

        wait(5, msec);
    }

    return 0;
}

// // =================================================== part 2 =========================================================

// #include "vex.h"
// #include "RobotConfig.h"
// #include "HandArmAction.h"
// #include "Drive.h"

// using namespace vex;

// double disfrontMM = 0.0;

// bool ff = false;
// bool reload_Now, grab_Now = false;
// bool shoot_Now = false;

// void setVelocityDrivetrain(double D_left, double D_right)
// {
//     DrivetrainLeft.setVelocity(D_left, pct);
//     DrivetrainRight.setVelocity(D_right, pct);
// }

// void Stop_And_SetStop_Drivetrain(vex::brakeType mode)
// {
//     DrivetrainLeft.setStopping(mode);
//     DrivetrainRight.setStopping(mode);
//     DrivetrainLeft.stop();
//     DrivetrainRight.stop();
// }

// void Reload()
// {
//     shoot.setVelocity(127, pct);
//     shoot.setMaxTorque(127, pct);
//     shoot.setStopping(brake);
//     shoot.spin(reverse);
//     wait(0.2, sec);
//     while (fabs(shoot.velocity(pct)) > 0)
//     {
//         wait(5, msec);
//     }
//     // wait(100, msec);
//     shoot.stop();
//     // shoot.spin(reverse);
//     // wait(200, msec);
//     // shoot.stop();
// }

// void Shootf()
// {
//     shoot.setVelocity(127, pct);
//     shoot.setMaxTorque(127, pct);
//     shoot.spin(forward);
//     wait(0.15, sec);
//     reload_Now = true;
// }

// void goShoot()
// {
//     Drive = false;
//     wait(75, msec);
//     LED.setColor(yellow);
//     double pwdOfauto = 1;
//     if (!shoot_Now)
//     {
//         Stop_And_SetStop_Drivetrain(brake);
//         setVelocityDrivetrain(50, 100);
//         DrivetrainLeft.spin(reverse);
//         DrivetrainRight.spin(reverse);
//         wait(350, msec);
//     }
//     else
//     {
//         setVelocityDrivetrain(90, 100);
//         DrivetrainLeft.spin(reverse);
//         DrivetrainRight.spin(reverse);
//         wait(100, msec);
//         pwdOfauto = 0.98;
//     }
//     // setVelocityDrivetrain(100, 100);
//     // DrivetrainLeft.spin(reverse);
//     // DrivetrainRight.spin(reverse);
//     // //
//     // wait(0.1, sec);
//     DrivetrainLeft.setMaxTorque(100, pct);
//     DrivetrainRight.setMaxTorque(100, pct);
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(reverse);
//     // ========= set up start slow ===============
//     const double startDis = 400.0;
//     const double stopDis = 85.0;

//     const double minSpeed = 15.0;
//     const double maxSpeed = 100.0;
//     // ===========================================
//     // wait(0.15, sec);
//     // setVelocityDrivetrain(90, 100);

//     // ===========================================
//     // Start Smoothstep Loop
//     // ===========================================
//     double Dis_GoShoot = sen.objectDistance(mm);

//     while (true)
//     {
//         Dis_GoShoot = sen.objectDistance(mm);

//         // ถึงระยะเป้าหมายแล้วออกจาก Loop
//         if (Dis_GoShoot <= stopDis)
//             break;

//         // Normalize ระยะ
//         double t = (Dis_GoShoot - stopDis) /
//                    (startDis - stopDis);

//         if (t > 1.0)
//             t = 1.0;

//         if (t < 0.0)
//             t = 0.0;

//         // Smoothstep
//         double smooth = t * t * (3.0 - 2.0 * t);

//         // คำนวณความเร็วหลัก
//         double currentSpeed = minSpeed + (maxSpeed - minSpeed) * smooth;

//         // ปรับความเร็วซ้ายและขวา
//         double leftSpeed = currentSpeed;
//         double rightSpeed = currentSpeed;

//         // จำกัดความเร็ว
//         if (leftSpeed < 0)
//             leftSpeed = 0;

//         if (rightSpeed > 127)
//             rightSpeed = 127;

//         // สั่งความเร็ว
//         setVelocityDrivetrain(leftSpeed * pwdOfauto, rightSpeed);

//         // สั่งถอยหลัง
//         DrivetrainLeft.spin(reverse);
//         DrivetrainRight.spin(reverse);

//         wait(10, msec);
//     }
//     // exit loop
//     // ============== ชิดคาน ================
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(reverse);
//     int leftStoppedCount = 0;
//     int rightStoppedCount = 0;
//     wait(0.1, sec);
//     while (leftStoppedCount < 2 ||
//            rightStoppedCount < 2)
//     {
//         wait(20, msec);

//         if (leftStoppedCount < 2)
//         {
//             if (fabs(DrivetrainLeft.velocity(pct)) <= 1)
//                 ++leftStoppedCount;
//             else
//                 leftStoppedCount = 0;

//             if (leftStoppedCount == 2)
//             {
//                 DrivetrainLeft.setStopping(brake);
//                 DrivetrainLeft.stop();
//             }
//         }

//         if (rightStoppedCount < 2)
//         {
//             if (fabs(DrivetrainRight.velocity(pct)) <= 1)
//                 ++rightStoppedCount;
//             else
//                 rightStoppedCount = 0;

//             if (rightStoppedCount == 2)
//             {
//                 DrivetrainRight.setStopping(brake);
//                 DrivetrainRight.stop();
//             }
//         }
//     }
//     // setVelocityDrivetrain(100, 100);
//     // DrivetrainLeft.spin(reverse);
//     // DrivetrainRight.spin(reverse);
//     // ============== shoot ===================
//     Shootf();
//     // ============== endshoot ====================
//     if (!shoot_Now)
//     {
//         setVelocityDrivetrain(100, 100);
//         DrivetrainLeft.spin(forward);
//         DrivetrainRight.spin(forward);
//         wait(0.1, sec);
//         setVelocityDrivetrain(100, 100);
//         DrivetrainLeft.spin(reverse);
//         DrivetrainRight.spin(forward);
//         wait(0.1, sec);
//     }
//     else
//     {
//         setVelocityDrivetrain(100, 100);
//         DrivetrainLeft.spin(forward);
//         DrivetrainRight.spin(forward);
//         wait(0.2, sec);
//         setVelocityDrivetrain(100, 100);
//         DrivetrainLeft.spin(reverse);
//         DrivetrainRight.spin(forward);
//         wait(0.2, sec);
//     }
//     // Stop_And_SetStop_Drivetrain(brake);
//     Stop_And_SetStop_Drivetrain(coast);
//     LED.setColor(black);
//     // ============== end ==================
//     Drive = true;
// }

// // void goShoot2()
// // {
// //     LED.setColor(yellow);
// //     double pwdOfauto = 1;
// //     setVelocityDrivetrain(95, 100);
// //     DrivetrainLeft.spin(reverse);
// //     DrivetrainRight.spin(reverse);
// //     // wait(150, msec);

// //     // setVelocityDrivetrain(100, 100);
// //     // DrivetrainLeft.spin(reverse);
// //     // DrivetrainRight.spin(reverse);
// //     // //
// //     // wait(0.1, sec);
// //     DrivetrainLeft.setMaxTorque(100, pct);
// //     DrivetrainRight.setMaxTorque(100, pct);
// //     setVelocityDrivetrain(100, 100);
// //     DrivetrainLeft.spin(reverse);
// //     DrivetrainRight.spin(reverse);
// //     // ========= set up start slow ===============
// //     const double startDis = 400.0;
// //     const double stopDis = 85.0;

// //     const double minSpeed = 25.0;
// //     const double maxSpeed = 100.0;
// //     // ===========================================
// //     // wait(0.15, sec);
// //     // setVelocityDrivetrain(90, 100);

// //     // ===========================================
// //     // Start Smoothstep Loop
// //     // ===========================================
// //     double Dis_GoShoot = sen.objectDistance(mm);

// //     while (true)
// //     {
// //         Dis_GoShoot = sen.objectDistance(mm);

// //         // ถึงระยะเป้าหมายแล้วออกจาก Loop
// //         if (Dis_GoShoot <= stopDis)
// //             break;

// //         // Normalize ระยะ
// //         double t = (Dis_GoShoot - stopDis) /
// //                    (startDis - stopDis);

// //         if (t > 1.0)
// //             t = 1.0;

// //         if (t < 0.0)
// //             t = 0.0;

// //         // Smoothstep
// //         double smooth = t * t * (3.0 - 2.0 * t);

// //         // คำนวณความเร็วหลัก
// //         double currentSpeed = minSpeed + (maxSpeed - minSpeed) * smooth;

// //         // ปรับความเร็วซ้ายและขวา
// //         double leftSpeed = currentSpeed;
// //         double rightSpeed = currentSpeed;

// //         // จำกัดความเร็ว
// //         if (leftSpeed < 0)
// //             leftSpeed = 0;

// //         if (rightSpeed > 127)
// //             rightSpeed = 127;

// //         // สั่งความเร็ว
// //         setVelocityDrivetrain(leftSpeed * pwdOfauto, rightSpeed);

// //         // สั่งถอยหลัง
// //         DrivetrainLeft.spin(reverse);
// //         DrivetrainRight.spin(reverse);

// //         wait(10, msec);
// //     }
// //     // exit loop
// //     // ============== ชิดคาน ================
// //     setVelocityDrivetrain(100, 100);
// //     DrivetrainLeft.spin(reverse);
// //     DrivetrainRight.spin(reverse);
// //     int leftStoppedCount = 0;
// //     int rightStoppedCount = 0;
// //     wait(0.2, sec);
// //     while (leftStoppedCount < 2 ||
// //            rightStoppedCount < 2)
// //     {
// //         wait(20, msec);

// //         if (leftStoppedCount < 2)
// //         {
// //             if (fabs(DrivetrainLeft.velocity(pct)) <= 1)
// //                 ++leftStoppedCount;
// //             else
// //                 leftStoppedCount = 0;

// //             if (leftStoppedCount == 2)
// //             {
// //                 DrivetrainLeft.setStopping(brake);
// //                 DrivetrainLeft.stop();
// //             }
// //         }

// //         if (rightStoppedCount < 2)
// //         {
// //             if (fabs(DrivetrainRight.velocity(pct)) <= 1)
// //                 ++rightStoppedCount;
// //             else
// //                 rightStoppedCount = 0;

// //             if (rightStoppedCount == 2)
// //             {
// //                 DrivetrainRight.setStopping(brake);
// //                 DrivetrainRight.stop();
// //             }
// //         }
// //     }
// //     // setVelocityDrivetrain(100, 100);
// //     // DrivetrainLeft.spin(reverse);
// //     // DrivetrainRight.spin(reverse);
// //     // ============== shoot ===================
// //     Shootf();
// //     // ============== endshoot ====================
// //     setVelocityDrivetrain(100, 100);
// //     DrivetrainLeft.spin(forward);
// //     DrivetrainRight.spin(forward);
// //     wait(0.2, sec);
// //     setVelocityDrivetrain(100, 100);
// //     DrivetrainLeft.spin(reverse);
// //     DrivetrainRight.spin(forward);
// //     wait(0.1, sec);
// //     // Stop_And_SetStop_Drivetrain(brake);
// //     Stop_And_SetStop_Drivetrain(coast);
// //     LED.setColor(black);
// //     // ============== end ==================
// // }
// void longshoot()
// {
//     const double backsen = 506;
//     const double fontsen = 518;
//     const double startsenfount = senFont.objectDistance(mm);
//     const double startsenback = sen.objectDistance(mm);
//     while (true)
//     {
//         setVelocityDrivetrain(60, 60);
//         DrivetrainLeft.spin(reverse);
//         DrivetrainRight.spin(reverse);
//         wait(0.8, sec);
//         break;
//     }
//     Shootf();
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(reverse);
//     DrivetrainRight.spin(forward);
//     wait(0.2, sec);
//     Stop_And_SetStop_Drivetrain(brake);
// }

// void shootAutoNOpp()
// {

//     /* code */

//     const double takeoverMM = 328.0;
//     const double slowMM = 262.0;
//     // const double grabMM = 200.0;
//     const double fastSpeed = 30.0;
//     // const double grabSpeed = 24.5;

//     LED.setColor(blue);
//     shoot_Now = true;

//     // คนขับพาหุ่นเข้ามาจนถึงระยะที่ระบบออโต้รับช่วง
//     while (disfrontMM > takeoverMM)
//     {
//         wait(5, msec);
//     }

//     LED.setColor(red);
//     Drive = false;
//     wait(70, msec); // ลูปขับมือทำงานทุก 10 ms
//     Stop_And_SetStop_Drivetrain(coast);
//     wait(80, msec);

//     DrivetrainLeft.setMaxTorque(100, pct);
//     DrivetrainRight.setMaxTorque(100, pct);
//     Arm.setMaxTorque(100, pct);
//     Arm.setVelocity(100, pct);
//     Arm.spin(forward);
//     // เร่งเฉพาะตอนที่ยังอยู่ห่างจากลูก
//     if (disfrontMM > slowMM)
//     {
//         setVelocityDrivetrain(fastSpeed, fastSpeed);
//         DrivetrainLeft.spin(forward);
//         DrivetrainRight.spin(forward);

//         while (disfrontMM > slowMM)
//         {
//             wait(4, msec);
//         }
//         LED.setColor(green);
//     }

//     // // เข้าช่วงจับด้วยความเร็วเดิม
//     // if (disfrontMM > grabMM)
//     // {
//     //     setVelocityDrivetrain(grabSpeed, grabSpeed);
//     //     DrivetrainLeft.spin(forward);
//     //     DrivetrainRight.spin(forward);

//     //     while (disfrontMM > grabMM)
//     //     {
//     //         wait(3, msec);
//     //     }
//     //     LED.setColor(purple);
//     // }

//     GrabNow();
//     // wait(100, msec);
//     Stop_And_SetStop_Drivetrain(brake);
//     setVelocityDrivetrain(100, 100);
//     DrivetrainLeft.spin(forward);
//     DrivetrainRight.spin(reverse);
//     wait(250, msec);
//     Stop_And_SetStop_Drivetrain(brake);
//     wait(0.5, sec);
//     longshoot();
//     // goShoot();

//     shoot_Now = false;
//     LED.setColor(black);
//     DrivetrainLeft.setMaxTorque(100, pct);
//     DrivetrainRight.setMaxTorque(100, pct);
//     // Stop_And_SetStop_Drivetrain(coast);

//     Drive = true;
// }

// // void shootAutoNOpp()
// // {
// //     Drive = false;
// //     wait(70, msec); // ลูปขับมือทำงานทุก 10 ms
// //     Stop_And_SetStop_Drivetrain(coast);
// //     // wait(80, msec);
// //     setVelocityDrivetrain(100, 100);
// //     DrivetrainLeft.spin(forward);
// //     DrivetrainRight.spin(forward);
// //     wait(0.2, sec);
// //     setVelocityDrivetrain(100, 100);
// //     DrivetrainLeft.spin(reverse);
// //     DrivetrainRight.spin(forward);
// //     wait(0.1, sec);
// //     for (int i = 0; i < 8; i++)
// //     {
// //         /* code */
// //         DrivetrainLeft.setMaxTorque(100, pct);
// //         DrivetrainRight.setMaxTorque(100, pct);
// //         setVelocityDrivetrain(100, 100);
// //         DrivetrainLeft.spin(forward);
// //         DrivetrainRight.spin(forward);

// //         const double takeoverMM = 325.0;
// //         const double slowMM = 300.0;
// //         // const double grabMM = 200.0;
// //         const double fastSpeed = 20.0;
// //         // const double grabSpeed = 24.5;

// //         LED.setColor(blue);
// //         shoot_Now = true;

// //         // คนขับพาหุ่นเข้ามาจนถึงระยะที่ระบบออโต้รับช่วง
// //         while (disfrontMM > takeoverMM)
// //         {
// //             wait(5, msec);
// //         }

// //         LED.setColor(red);
// //         // Drive = false;
// //         // wait(70, msec); // ลูปขับมือทำงานทุก 10 ms
// //         // Stop_And_SetStop_Drivetrain(coast);
// //         // wait(80, msec);

// //         DrivetrainLeft.setMaxTorque(100, pct);
// //         DrivetrainRight.setMaxTorque(100, pct);

// //         // เร่งเฉพาะตอนที่ยังอยู่ห่างจากลูก
// //         if (disfrontMM > slowMM)
// //         {
// //             setVelocityDrivetrain(fastSpeed, fastSpeed);
// //             DrivetrainLeft.spin(forward);
// //             DrivetrainRight.spin(forward);

// //             while (disfrontMM > slowMM)
// //             {
// //                 wait(4, msec);
// //             }
// //             LED.setColor(green);
// //         }

// //         // // เข้าช่วงจับด้วยความเร็วเดิม
// //         // if (disfrontMM > grabMM)
// //         // {
// //         //     setVelocityDrivetrain(grabSpeed, grabSpeed);
// //         //     DrivetrainLeft.spin(forward);
// //         //     DrivetrainRight.spin(forward);

// //         //     while (disfrontMM > grabMM)
// //         //     {
// //         //         wait(3, msec);
// //         //     }
// //         //     LED.setColor(purple);
// //         // }
// //         DrivetrainLeft.setMaxTorque(100, pct);
// //         DrivetrainRight.setMaxTorque(100, pct);
// //         GrabNow();
// //         // wait(500, msec);
// //         Stop_And_SetStop_Drivetrain(brake);
// //         setVelocityDrivetrain(100, 100);
// //         DrivetrainLeft.spin(forward);
// //         DrivetrainRight.spin(reverse);
// //         wait(200, msec);
// //         // Stop_And_SetStop_Drivetrain(brake);
// //         goShoot2();

// //         shoot_Now = false;
// //         LED.setColor(black);
// //         // Stop_And_SetStop_Drivetrain(coast);
// //     }
// //     Drive = true;
// // }

// int distanceDisFront()
// {
//     while (true)
//     {
//         disfrontMM = senFont.objectDistance(mm);
//         wait(5, msec);
//     }
// }

// int AutoReload()
// {
//     while (true)
//     {
//         if (reload_Now)
//         {
//             Reload();
//             reload_Now = !reload_Now;
//         }
//         wait(20, msec);
//     }
//     return 0;
// }

// int AutoGrab()
// {
//     while (true)
//     {
//         if (grab_Now)
//         {
//             Grab();
//             grab_Now = !grab_Now;
//         }
//         wait(20, msec);
//     }
//     return 0;
// }

// void Start()
// {
//     if (!ff)
//     {
//         Drive = false;
//         Brain.Timer.reset();
//         wait(0.1, seconds);
//         setVelocityDrivetrain(25, 25);
//         grab_Now = true;
//         DrivetrainLeft.spin(reverse);
//         DrivetrainRight.spin(reverse);
//         wait(0.8, seconds);
//         Shootf();
//         Drive = true;
//         ff = true;
//     }
// }
