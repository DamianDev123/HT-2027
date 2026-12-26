package org.firstinspires.ftc.teamcode.Solvers.Constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class ShootingWhileMovingConstants {
    public static volatile boolean brakeBeforeShot = true;

    public static volatile double shotLatency = 0.05;
    public static volatile double powerDelay = 0.0;
    public static volatile double turretLead = 0.07;
    public static volatile double brakeTime = 0.5;
    public static volatile double tauForward = 0.4;
    public static volatile double tauStrafe = 0.4;

    public static volatile double velocityWeight = 1.0;
    public static volatile double measuredAccelWeight = 0.0;
    public static volatile double motorPowerWeight = 1.0;
    public static volatile double brakeWeight = 1.0;

    public static volatile double radialInGain = 4.5;
    public static volatile double radialOutGain = 4.8;
    public static volatile double tangentialGain = 5.5;
    public static volatile double autoRadialGain = 5.0;
    public static volatile double autoTangentialGain = 8.0;

    public static volatile double minSpeed = 4.0;
    public static volatile double accelSmoothing = 0.3;
    public static volatile double maxAccel = 300.0;
    public static volatile double idlePower = 0.02;
    public static volatile int iterations = 5;

    public static volatile double shooterOffsetX = 0.566141732283465;
    public static volatile double shooterOffsetY = 0.0;
}
