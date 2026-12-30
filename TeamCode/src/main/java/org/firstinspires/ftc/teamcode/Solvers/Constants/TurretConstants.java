package org.firstinspires.ftc.teamcode.Solvers.Constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConstants {

    public static volatile double SERVO_OFFSET = 0.004;

    public static volatile double[] angleValues = new double[] {Math.toRadians(-180), Math.toRadians(180)};
    public static volatile double[] servoPositions = new double[] {0, 1}; //TODO: tune


    public static volatile double MIN_ANGLE = -360.0;
    public static volatile double MAX_ANGLE = 360.0;

    public static volatile double TURRET_OFFSET_X = 0;
    public static volatile double TURRET_OFFSET_Y = 0;

    // Pause feeding while the turret swings around after crossing +-180
    public static volatile boolean waitForTurret = true;
    // How fast the turret swings (degrees/s). Lower it if balls still fire before it arrives
    public static volatile double turretSpeed = 600;
    public static volatile double turretTolerance = 10;
    // Stop feeding this long before a wrap (s), so a ball already on its way gets out first
    public static volatile double wrapLead = 0.1;

}