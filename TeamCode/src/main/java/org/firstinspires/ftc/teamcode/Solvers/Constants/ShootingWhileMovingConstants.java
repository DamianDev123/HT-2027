package org.firstinspires.ftc.teamcode.Solvers.Constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class ShootingWhileMovingConstants {
    // Aim for where the robot will stop when the stick is released and it is sensed braking
    public static volatile boolean senseBraking = true;
    // Time to stop (s) = speed / deceleration. Below full = braking, above none = still driving
    public static volatile double brakeFullTimeToStop = 0.7;
    public static volatile double brakeNoneTimeToStop = 0.7;
    public static volatile double brakeSmoothing = 0.5;
    // Pause feeding during a hard stop until the robot is slower than this (in/s)
    public static volatile boolean holdFireWhileBraking = true;
    public static volatile double holdFireSpeed = 5.0;

    // Spin the flywheel up for the velocity the robot will have this far ahead (s)
    public static volatile double flywheelLead = 0.25;
    // While moving, only feed when the flywheel is this close to the needed speed (ticks/s)
    public static volatile boolean waitForFlywheel = true;
    public static volatile double maxUnderspeed = 40;
    public static volatile double maxOverspeed = 45;
    // Longest pause for the flywheel (s), then feed for flywheelFeedTime (s) even if it's off speed
    public static volatile double maxFlywheelWait = 0.25;
    public static volatile double flywheelFeedTime = 0.15;

    public static volatile double shotLatency = 0.05;
    public static volatile double powerDelay = 0.0;
    public static volatile double turretLead = 0.07;
    public static volatile double brakeTime = 0.5;
    public static volatile double tauForward = 0.4;
    public static volatile double tauStrafe = 0.4;

    public static volatile double velocityWeight = 1.0;
    // 1 = correct the motor power model with the measured acceleration, 0 = model only
    public static volatile double measuredAccelWeight = 1;
    // How much of a stick change is applied right away, before it can be measured
    public static volatile double motorPowerWeight = 1.0;
    public static volatile double brakeWeight = 1.0;

    public static volatile double radialInGain = 1.0;
    public static volatile double radialOutGain = 1.0;
    public static volatile double tangentialGain = 1.0;
    public static volatile double autoRadialGain = 1.0;
    public static volatile double autoTangentialGain = 1.0;

    public static volatile double minSpeed = 4.0;
    public static volatile double accelSmoothing = 0.3;
    public static volatile double maxAccel = 300.0;
    public static volatile double idlePower = 0.02;
    public static volatile int iterations = 5;

    public static volatile double shooterOffsetX = 0.566141732283465;
    public static volatile double shooterOffsetY = 0.0;
}
