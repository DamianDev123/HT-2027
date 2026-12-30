package org.firstinspires.ftc.teamcode.Solvers.Constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class LauncherConstants {
    public static volatile double velocityTolerance = 10;
    public static volatile double maxPower = 1.0;
    public static volatile double hoodAngle = 0; // degrees
    public static volatile double overspeedPower = -0.2;

    // Error (ticks/s) above which bang-bang takes over from PID
    public static volatile double bangBangThreshold = 50;

    // PID + feedforward, used within bangBangThreshold. Run the ShooterAutoTune opmode to find these
    public static volatile double kS = 0.06055;
    public static volatile double kV = 0.0003269;
    public static volatile double kP = 0.004801;
    public static volatile double kI = 0.007617;
    public static volatile double kD = 0.0;
    public static volatile double maxIntegralPower = 0.15;

    public static volatile double speed = 1500;
    public static volatile double goalDistance = 0;
    public static volatile double manualSpeed = 1500;
    public static volatile boolean manual = false;
    public static volatile boolean enabled = true;

    // Angle of the hood itself, in degrees from horizontal (negative = below). Not the ball's angle
    public static volatile double hoodMinAngle = -25.0;
    public static volatile double hoodMaxAngle = 0.0;
    // Servo position when the hood is at hoodMinAngle. Change both together
    public static volatile double hoodZeroPosition = 0;
    // Axon Mini (355 degrees over 500-2500 us) through a 3.176:1 reduction
    public static volatile double hoodDegreesPerPosition = 1800 * (355.0 / 2000) / 3.176;

    // Shot physics (inches, degrees). Hood angle and flight time come from these
    // Ball's angle above horizontal = this + hood angle. 90 assumes the ball leaves at a right angle
    // to the hood, so -25 shoots at 65. To check: film a shot side-on, then measured angle - hood angle
    public static volatile double launchAngleAtZeroHood = 90.0;
    public static volatile double launchHeight = 9.7;
    public static volatile double goalHeight = 74.0;
    // Never shoot flatter than this (ball's angle above horizontal). 90 - 25 is the hood's limit
    public static volatile double flattestShot = 90-25;

    public static volatile double offsetR = 0;
    public static volatile double hoodOffset = 0.0; // degrees

    public static volatile double LAUNCHER_MIN_VELOCITY = 1000;
    public static volatile double LAUNCHER_MAX_VELOCITY = 2500;
}
