package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.TurretConstants.*;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.helpers.HelpersFunction;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;
import org.firstinspires.ftc.teamcode.Globals.Robot;

public class Turret extends SubsystemBase {

    private final Robot robot = Robot.getInstance();

    public static volatile double TargetAngle = 0;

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
                SERVO_CENTER + SERVO_PPR * radians,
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
        setTargetAngle(getHiveAngle());
    }

    @Override
    public void periodic() {
        aim();
        robot.telemetry.addData("RobotPose", robot.getPose());
        robot.telemetry.addData("turretAngle", TargetAngle);
    }

    @Override
    public void onNewExHubBulkData() {
       setServoAngle(TargetAngle);
    }

    public InstantCommand InitTurret() {
        return new InstantCommand(this::aim);
    }
}