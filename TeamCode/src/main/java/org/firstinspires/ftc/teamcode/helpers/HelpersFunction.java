package org.firstinspires.ftc.teamcode.helpers;

import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import java.util.Arrays;
import java.util.List;

public class HelpersFunction {

    public static final List<Pose> POINTS = Arrays.asList(
            new Pose(94.4892, 1.5193, Math.toRadians(-90)),
            new Pose(0.7637, 47.0259, Math.toRadians(180)),
            new Pose(46.2996, 140.412, Math.toRadians(90)),
            new Pose(140.6225, 94.7399, 0)
    );

    public static Pose getClosestPointHeading(Pose currentPose) {
        Pose closestPoint = null;
        double minDistance = Double.MAX_VALUE;

        for (Pose point : POINTS) {
            double distance = Math.hypot(
                    currentPose.x() - point.x(),
                    currentPose.y() - point.y()
            );

            if (distance < minDistance) {
                minDistance = distance;
                closestPoint = point;
            }
        }

        assert closestPoint != null;
        return closestPoint;
    }
    public static class ShotParameters {
        public double hoodAngle; // degrees of hood travel
        public double turretAngle; // radians (robot frame)
        public double flywheelTicks; // motor ticks/s

        public ShotParameters(double hoodAngle, double turretAngle, double flywheelTicks) {
            this.hoodAngle = hoodAngle;
            this.turretAngle = turretAngle;
            this.flywheelTicks = flywheelTicks;
        }

        public ShotParameters() {
            this(0, 0, 0);
        }

        public void set(double hoodAngle, double turretAngle, double flywheelTicks) {
            this.hoodAngle = hoodAngle;
            this.turretAngle = turretAngle;
            this.flywheelTicks = flywheelTicks;
        }
    }
    public static double wrapAngleRadians(double angle) {
        while (angle <= -Math.PI) angle += 2 * Math.PI;
        while (angle > Math.PI) angle -= 2 * Math.PI;
        return angle;
    }

    public static double wrapAngleDegrees(double angle) {
        while (angle <= -180) angle += 360;
        while (angle > 180) angle -= 360;
        return angle;
    }
}