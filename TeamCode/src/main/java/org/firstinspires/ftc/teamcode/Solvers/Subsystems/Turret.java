
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.Globals.Robot;

@Configurable
public class Turret extends SubsystemBase {

    private final Robot robot = Robot.getInstance();

    // ==========================================
    // SERVO CONTROL
    // ==========================================

    public static double SERVO_CENTER = 0.441;

    public static double SERVO_PPR =
            (0.681 - 0.5) / (Math.PI / 2.0);

    public static double SERVO_OFFSET = 0.004;

    public static double SERVO_MIN = 0.0;
    public static double SERVO_MAX = 1.0;

    private void setServoAngle(double degrees) {

        // Enforce mechanical limits
        degrees = clamp(degrees, MIN_ANGLE, MAX_ANGLE);

        double radians = Math.toRadians(degrees);

        double position =
                SERVO_CENTER + SERVO_PPR * radians;

        position = clamp(position, SERVO_MIN, SERVO_MAX);

        robot.turretLeft.set(
                clamp(position + SERVO_OFFSET, SERVO_MIN, SERVO_MAX)
        );

        robot.turretRight.set(
                clamp(position - SERVO_OFFSET, SERVO_MIN, SERVO_MAX)
        );
    }

    // ==========================================
    // MECHANICAL LIMITS
    // ==========================================

    public static double MIN_ANGLE = -180.0;
    public static double MAX_ANGLE = 180.0;

    public static double TOLERANCE = 2.0;

    // ==========================================
    // AUTOMATIC ALIGNMENT
    // ==========================================

    public static boolean AUTO_ALIGN = true;

    // ==========================================
    // POSITION-DEPENDENT HIVE OFFSET
    // ==========================================

    public static double OFFSET_0 = 0;
    public static double OFFSET_1 = 0;

    // ==========================================
    // TURRET PHYSICAL OFFSET
    // ==========================================

    public static double TURRET_OFFSET_X = 0;
    public static double TURRET_OFFSET_Y = 0;

    // ==========================================
    // TURRET STATE
    // ==========================================

    public double currentAngle = 0;

    public static double TargetAngle = 0;

    public double targetAngularVelocity = 0;

    public boolean Near = false;
    public boolean enabled = true;

    public boolean shotOnMove = false;

    // ==========================================
    // UTILITY
    // ==========================================

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(value, max));
    }

    private double wrapDegrees(double angle) {
        return ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
    public static double getHiveOffset(double robotX, double robotY) {

        Robot robot = Robot.getInstance();

        Pose hivePose = robot.getHive();

        double deltaX = robotX - hivePose.x();
        double deltaY = robotY - hivePose.y();

        double positionAngle = Math.toDegrees(
                Math.atan2(deltaY, deltaX)
        );

        positionAngle = Math.abs(
                ((positionAngle % 360) + 540) % 360 - 180
        );

        double[] angles = {
                0, 45, 90, 135, 180
        };

        return robot.hiveIndex == 0
                ? getHiveOffset(deltaX)
                : -getHiveOffset(deltaX);
    }

    private double getClosestValidAngle(double angle) {

        return clamp(angle, MIN_ANGLE, MAX_ANGLE);
    }

    // ==========================================
    // POSITION-DEPENDENT OFFSET INTERPOLATION
    // ==========================================

    private double getOptimalHiveOffset(double positionAngle) {

        return robot.hiveIndex == 0
                ? OFFSET_0
                : -OFFSET_1;
    }

    // ==========================================
    // TURRET PIVOT GEOMETRY
    // ==========================================

    private double getTurretPivotX(Pose pose) {

        double heading = pose.heading();

        return pose.x()
                + TURRET_OFFSET_X * Math.cos(heading)
                - TURRET_OFFSET_Y * Math.sin(heading);
    }

    private double getTurretPivotY(Pose pose) {

        double heading = pose.heading();

        return pose.y()
                + TURRET_OFFSET_X * Math.sin(heading)
                + TURRET_OFFSET_Y * Math.cos(heading);
    }

    // ==========================================
    // HIVE ANGLE CALCULATION
    // ==========================================

    public static double offset = 0;
    public static double getHiveOffset(double deltaX){
        PanelsTelemetry.INSTANCE.getTelemetry().addData("deltaX",deltaX);
        return -0.05*(deltaX*deltaX)-0.6;
    }

    public double getHiveAngle() {

        Pose robotPose = robot.getRawPose();
        Pose hivePose = robot.getHive();

        double deltaX = robotPose.x() - hivePose.x();
        double deltaY = robotPose.y() - hivePose.y();

        double positionAngle = wrapDegrees(
                Math.toDegrees(Math.atan2(deltaY, deltaX))
        );

        positionAngle = wrapDegrees(positionAngle);

        double optimalOffset = getOptimalHiveOffset(positionAngle);

        double turretX = getTurretPivotX(robotPose);
        double turretY = getTurretPivotY(robotPose);

        double turretDeltaX = hivePose.x() - turretX;
        double turretDeltaY = hivePose.y() - turretY;

        double fieldAngle = wrapDegrees(
                Math.toDegrees(Math.atan2(turretDeltaY, turretDeltaX))
        );

        double robotHeading = wrapDegrees(
                Math.toDegrees(robotPose.heading())
        );

        double angle = wrapDegrees(fieldAngle - robotHeading);

        angle += robot.hiveIndex == 0
                ? optimalOffset
                : -optimalOffset;

        return wrapDegrees(-angle);
    }

    // ==========================================
    // TARGET CONTROL
    // ==========================================

    public void setTargetAngle(double angle) {
        setTargetAngle(angle, 0);
    }

    public void setTargetAngle(
            double angle,
            double angularVelocity
    ) {

        TargetAngle = getClosestValidAngle(angle);

        targetAngularVelocity = angularVelocity;

        setServoAngle(TargetAngle);
    }

    // ==========================================
    // SHOT ON THE MOVE
    // ==========================================

    public void setShotOnMoveTarget(
            double angle,
            double angularVelocity
    ) {

        shotOnMove = true;
        AUTO_ALIGN = false;

        //setTargetAngle(angle, angularVelocity);
    }

    public void clearShotOnMoveTarget() {

        shotOnMove = false;
        targetAngularVelocity = 0;

        AUTO_ALIGN = true;
    }

    // ==========================================
    // ALIGNMENT CONTROL
    // ==========================================

    public void disableAutoAlign() {
        AUTO_ALIGN = false;
    }

    public void alignToHive() {

        AUTO_ALIGN = true;
        shotOnMove = false;
    }

    // ==========================================
    // TURRET UPDATE
    // ==========================================

    public void updateTurret() {

        currentAngle = TargetAngle;

        Near = Math.abs(
                TargetAngle - currentAngle
        ) <= TOLERANCE;
    }

    @Override
    public void periodic() {

        if (!enabled) {
            return;
        }

        setTargetAngle(getHiveAngle());


        updateTurret();
    }
}
