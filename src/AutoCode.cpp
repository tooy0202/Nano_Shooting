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
static std::atomic<bool> shootFarRequested{false};

void RequestShootAutoNOpp()
{
    autoNoppRequested.store(true);
}

void RequestGoShoot()
{
    goShootRequested.store(true);
}

void RequestShootFar()
{
    shootFarRequested.store(true);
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
        else if(turn_num == 2)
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

// void ShootFar()
// {
//     const double targetMM = 594.0;
//     const double toleranceMM = 15.0;
//     const double maxDistanceJumpMM = 36.0;
//     const double slowZoneMM = 200.0;
//     const double minSpeed = 18.0;
//     const double maxSpeed = 45.0;
//     const double stoppedSpeed = 3.0;
//     const int sampleMs = 20;
//     const int timeoutMs = 2500;
//     const int requiredSamples = 3;

//     Drive = false;
//     I_am_shoot_now = true;
//     LED.setColor(blue_violet);
//     wait(25, msec);
//     Stop_And_SetStop_Drivetrain(brake);
//     DrivetrainLeft.setMaxTorque(100, pct);
//     DrivetrainRight.setMaxTorque(100, pct);

//     double lastDistanceMM = 0.0;
//     int stableSamples = 0;
//     for (int elapsed = 0; elapsed < timeoutMs; elapsed += sampleMs)
//     {
//         const double distanceMM = sen.objectDistance(mm);
//         const bool valid = sen.isObjectDetected() && distanceMM > 0.0;
//         const bool jump = valid && lastDistanceMM > 0.0
//                        && fabs(distanceMM - lastDistanceMM) > maxDistanceJumpMM;
//         lastDistanceMM = valid ? distanceMM : 0.0;

//         const double errorMM = targetMM - distanceMM;
//         const double remainingMM = fabs(errorMM);
//         const bool atTarget = valid && !jump && remainingMM <= toleranceMM;

//         if (!valid || jump || atTarget)
//         {
//             Stop_And_SetStop_Drivetrain(brake);
//         }
//         else
//         {
//             const double t = remainingMM >= slowZoneMM ? 1.0 : remainingMM / slowZoneMM;
//             const double smooth = t * t * (3.0 - 2.0 * t);
//             const double speed = minSpeed + (maxSpeed - minSpeed) * smooth;

//             // Driving forward increases the distance measured by sen.
//             const vex::directionType direction = errorMM > 0.0 ? forward : reverse;
//             setVelocityDrivetrain(speed, speed);
//             DrivetrainLeft.spin(direction);
//             DrivetrainRight.spin(direction);
//         }

//         const bool wheelsStopped = fabs(DrivetrainLeft.velocity(pct)) <= stoppedSpeed
//                                 && fabs(DrivetrainRight.velocity(pct)) <= stoppedSpeed;
//         stableSamples = atTarget && wheelsStopped && !reload_Now ? stableSamples + 1 : 0;
//         if (stableSamples >= requiredSamples)
//         {
//             break;
//         }

//         wait(sampleMs, msec);
//     }

//     Stop_And_SetStop_Drivetrain(brake);
//     if (stableSamples >= requiredSamples)
//     {
//         LED.setColor(green);
//         Shootf();
//         LED.setColor(black);
//     }
//     else
//     {
//         LED.setColor(red);
//     }

//     I_am_shoot_now = false;
//     Drive = true;
// }
void ShootFar()
{
    const double slowAtMM = 400.0;
    const double brakeAtMM = 1200.0;
    // const double minShotMM = 900.0;
    const double maxSensorMM = 2000.0;
    const int sampleMs = 10;
    const int grabTimeoutMs = 500;
    const int reverseTimeoutMs = 2500;

    // หยุดก่อน แล้วรอชุดจับลูกที่ shootAutoNOpp() สั่งไว้ให้เสร็จ
    Stop_And_SetStop_Drivetrain(brake);
    for (int elapsed = 0; elapsed < grabTimeoutMs;
         elapsed += sampleMs)
    {
        wait(sampleMs, msec);
    }

    // double rearMM = disfrontMM;
    // if (grab_Now || reload_Now || !(disfrontMM >= minShotMM && disfrontMM <= maxSensorMM))
    // {
    //     LED.setColor(red);
    //     return;
    // }

    // ถอยเร็วเมื่อยังห่างจากคาน ค่าจากเซนเซอร์หลังจะลดลงขณะถอย
    int elapsedMs = 0;
    if (disfrontMM < slowAtMM)
    {
        setVelocityDrivetrain(90, 100);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);

        while (disfrontMM < slowAtMM && disfrontMM <= maxSensorMM &&
               elapsedMs < reverseTimeoutMs)
        {
            wait(sampleMs, msec);
            elapsedMs += sampleMs;
            // rearMM = sen.objectDistance(mm);
        }
    }

    // พอเข้าเขตชะลอ ให้ถอยช้าจนถึงจุดเบรก
    if (disfrontMM < brakeAtMM && disfrontMM >= slowAtMM && elapsedMs < reverseTimeoutMs)
    {
        setVelocityDrivetrain(18, 20);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(reverse);
        hand.extend(cylinder2);
        wait(0.1, sec);
        hand.retract(cylinder2);
        while (disfrontMM < brakeAtMM && disfrontMM >= maxSensorMM &&
               elapsedMs < reverseTimeoutMs)
        {
            wait(sampleMs, msec);
            elapsedMs += sampleMs;
            // rearMM = sen.objectDistance(mm);
        }
    }

    // เบรกที่ระยะยิง ถ้าถอยไม่ถึงหรือเซนเซอร์อ่านผิด ให้ยกเลิก
    Stop_And_SetStop_Drivetrain(coast);
    // if (!(disfrontMM > 0.0 && disfrontMM <= brakeAtMM) || elapsedMs >= reverseTimeoutMs)
    // {
    //     LED.setColor(red);
    //     return;
    // }

    // อ่านระยะซ้ำหลังเบรก ถ้าไหลเข้าไปใกล้คานเกินไป ให้ยกเลิกการยิง
    wait(50, msec);
    // rearMM = sen.objectDistance(mm);
    // if (!(disfrontMM >= minShotMM && disfrontMM <= slowAtMM))
    // {
    //     LED.setColor(red);
    //     return;
    // }

    LED.setColor(green);
    ++countBBinload;
    Shootf();

    // เดินหน้าแล้วหันกลับไปเตรียมรับลูกถัดไป
    setVelocityDrivetrain(100, 100);
    DrivetrainLeft.spin(forward);
    DrivetrainRight.spin(forward);
    wait(200, msec);

    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(forward);
    wait(150, msec);

    Stop_And_SetStop_Drivetrain(coast);
    LED.setColor(black);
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
            if (fabs(DrivetrainLeft.velocity(pct)) <= 2)
                ++leftStoppedCount;
            else
                leftStoppedCount = 0;

            if (leftStoppedCount == 2)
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
<<<<<<< HEAD
    //====
    // if (countBBinload % 2 == 0)
    // {
    //     DrivetrainRight.setVelocity(40, pct);
    //     DrivetrainRight.spin(forward);
    // }
    // countBBinload = countBBinload + 1;
    //=====
    // setVelocityDrivetrain(100, 100);
    // DrivetrainLeft.spin(reverse);
    // DrivetrainRight.spin(reverse);
    // ============== shoot ====================
    hand.retract(cylinder2);
    // wait(70, msec);
    DrivetrainLeft.stop();
    Shootf();
    // ============== endshoot ====================
    if (!shoot_Now)
    {
        setVelocityDrivetrain(100, 100);
        DrivetrainLeft.spin(forward);
        DrivetrainRight.spin(forward);
        wait(0.1, sec);
        setVelocityDrivetrain(100, 100);
        DrivetrainLeft.spin(reverse);
        DrivetrainRight.spin(forward);
        wait(0.1, sec);
=======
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
>>>>>>> c69340eebf257b71a9d09f5cacb961caa3f7ac67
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

void shootAutoNOpp()
{

    /* code */

<<<<<<< HEAD
    const double takeoverMM = 325.0;
    const double slowMM = 256.0;
=======
    const double takeoverMM = 315.0;
    const double slowMM = 240.0;
>>>>>>> c69340eebf257b71a9d09f5cacb961caa3f7ac67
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
        if (timeout >= 400)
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

    GrabNow();
    // wait(100, msec);
    Stop_And_SetStop_Drivetrain(brake);
    setVelocityDrivetrain(90, 100);
    DrivetrainLeft.spin(reverse);
    DrivetrainRight.spin(reverse);
    wait(250, msec);

    // ShootFar();
    goShoot();

    WaitTimeDef = 250;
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
        // setVelocityDrivetrain(30, 30);
        // DrivetrainLeft.spin(reverse);
        // DrivetrainRight.spin(reverse);
        grab_Now = true;
        // DrivetrainLeft.spin(reverse);
        // DrivetrainRight.spin(forward);
        wait(0.12, seconds);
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
            else if (shootFarRequested.exchange(false))
            {
                ShootFar();
            }
        }

        wait(5, msec);
    }

    return 0;
}
