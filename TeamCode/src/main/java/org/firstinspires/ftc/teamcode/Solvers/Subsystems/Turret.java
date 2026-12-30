package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.TurretConstants.*;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.helpers.HelpersFunction;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;
import org.firstinspires.ftc.teamcode.helpers.TurretSwing;
import org.firstinspires.ftc.teamcode.Globals.Robot;

public class Turret extends SubsystemBase {

    private final Robot robot = Robot.getInstance();

    public static volatile double TargetAngle = 0;

    private final TurretSwing swing = new TurretSwing();
    private volatile boolean ready = true;

    public double SERVO_MIN = Math.min(
            getServoPosFromAngle(Math.toRadians(MIN_ANGLE)),
            getServoPosFromAngle(Math.toRadians(MAX_ANGLE)));
    public double SERVO_MAX = Math.max(
            getServoPosFromAngle(Math.toRadians(MIN_ANGLE)),
            getServoPosFromAngle(Math.toRadians(MAX_ANGLE)));

    public double getServoPosFromAngle(double angleRad) {
        return (angleRad - angleValues[0]) *
                (servoPositions[1] - servoPositions[0]) / (angleValues[1] - angleValues[0])
                + servoPositions[0];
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
        return HelpersFunction.wrapAngleDegrees(angle);
    }


    public void setTargetAngle(double degrees) {
        TargetAngle = clamp(degrees, MIN_ANGLE, MAX_ANGLE);
    }

    private void setServoAngle(double degrees) {
        double clampedDegrees = clamp(degrees, MIN_ANGLE, MAX_ANGLE);
        double radians = Math.toRadians(clampedDegrees);
        double position = clamp(
                getServoPosFromAngle(radians),
                SERVO_MIN,
                SERVO_MAX
        );

        robot.turretLeft.set(clamp(position + SERVO_OFFSET, SERVO_MIN, SERVO_MAX));
        robot.turretRight.set(clamp(position - SERVO_OFFSET, SERVO_MIN, SERVO_MAX));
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
        aim();
        ready = swing.update(
                TargetAngle, System.nanoTime() / 1e9, turretSpeed, turretTolerance, wrapLead);
        robot.telemetry.addData("RobotPose", robot.getPose());
        robot.telemetry.addData("turretAngle", TargetAngle);
        robot.telemetry.addData("Turret Ready", isReady());
    }

    @Override
    public void onNewExHubBulkData() {
       setServoAngle(TargetAngle);
    }

    /** False while the turret is swinging around, or is about to. */
    public boolean isReady() {
        return ready || !waitForTurret;
    }

    public InstantCommand InitTurret() {
        return new InstantCommand(this::aim);
    }
}