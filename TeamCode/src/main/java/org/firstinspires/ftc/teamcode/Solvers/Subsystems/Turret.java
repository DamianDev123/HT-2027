package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.TurretConstants.*;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;

public class Turret extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    public static volatile double TargetAngle = 0;

    public void resetForOpMode() {
        TargetAngle = 0;
    }

    public double getHiveAngle() {
        Pose pose = robot.getRawPose();
        Pose hive = robot.getHive();
        double heading = pose.heading();

        double x = pose.x()
                + TURRET_OFFSET_X * Math.cos(heading)
                - TURRET_OFFSET_Y * Math.sin(heading);
        double y = pose.y()
                + TURRET_OFFSET_X * Math.sin(heading)
                + TURRET_OFFSET_Y * Math.cos(heading);

        double angle = Math.toDegrees(
                heading - Math.atan2(hive.y() - y, hive.x() - x)
        );
        return Math.IEEEremainder(angle, 360);
    }

    public void setTargetAngle(double degrees) {
        TargetAngle = clamp(degrees, MIN_ANGLE, MAX_ANGLE);
    }

    private void setServoAngle(double degrees) {
        double clampedDegrees = clamp(degrees, MIN_ANGLE, MAX_ANGLE);
        double radians = Math.toRadians(clampedDegrees);
        double position = clamp(
                SERVO_CENTER + SERVO_PPR * radians,
                SERVO_MIN,
                SERVO_MAX
        );

        robot.turretLeft.setPosition(clamp(position + SERVO_OFFSET, SERVO_MIN, SERVO_MAX));
        robot.turretRight.setPosition(clamp(position - SERVO_OFFSET, SERVO_MIN, SERVO_MAX));
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(value, max));
    }

    private void aim() {
        setTargetAngle(Robot.shootingWhileMovingEnabled
                ? ShootingWhileMoving.getTurretAngle()
                : getHiveAngle());
    }

    @Override
    public void periodic() {
        if (enabled) {
            aim();
        }
    }

    @Override
    public void onNewExHubBulkData() {
        if (enabled) {
            setServoAngle(TargetAngle);
        }
    }

    public Command initTurret() {
        return instant(this::aim);
    }
}
