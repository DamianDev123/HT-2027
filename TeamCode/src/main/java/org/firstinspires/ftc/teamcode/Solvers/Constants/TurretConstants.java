package org.firstinspires.ftc.teamcode.Solvers.Constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConstants {

    public static volatile double SERVO_CENTER = 0.441;
    public static volatile double SERVO_PPR = (0.681 - 0.5) / (Math.PI / 2.0);
    public static volatile double SERVO_OFFSET = 0.004;

    public static volatile double SERVO_MIN = 0.0;
    public static volatile double SERVO_MAX = 1.0;

    public static volatile double MIN_ANGLE = -180.0;
    public static volatile double MAX_ANGLE = 180.0;

    public static volatile double TURRET_OFFSET_X = 0;
    public static volatile double TURRET_OFFSET_Y = 0;
    public static volatile boolean enabled = true;
}