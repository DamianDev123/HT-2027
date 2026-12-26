package org.firstinspires.ftc.teamcode.Solvers.Constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class LauncherConstants {
    public static volatile double velocityTolerance = 10;
    public static volatile double maxPower = 1.0;
    public static volatile double hoodPos = 0.8;
    public static volatile double kV = 0.00034;

    public static volatile double speed = 1500;
    public static volatile double goalDistance = 0;
    public static volatile double manualSpeed = 1500;
    public static volatile boolean manual = false;
    public static volatile boolean enabled = true;

    public static volatile double hoodMinPosition = 0.0;
    public static volatile double hoodMaxPosition = 1.0;

    public static volatile double shooterHeight = 6.0;
    public static volatile double hiveHeightT = 74.0;
    public static volatile double shootingAngle = 75.0;
    public static volatile double gravity = 386.09;

    public static volatile double offsetR = 0;
    public static volatile double hoodOffset = 0.0;

    public static volatile double LAUNCHER_MIN_VELOCITY = 1000;
    public static volatile double LAUNCHER_MAX_VELOCITY = 2500;
}
