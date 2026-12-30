
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;
import org.firstinspires.ftc.teamcode.Globals.Constants;
import org.firstinspires.ftc.teamcode.Globals.Robot;

@Configurable
public class Drivetrain extends SubsystemBase {

    private final Robot robot = Robot.getInstance();

    // Flower align tuning: power per inch sideways, power per radian of heading, and the cap on both
    public static double flowerAlignKP = 0.1;
    public static double flowerAlignHeadingKP = 1.0;
    public static double flowerAlignMaxPower = 0.5;

    public void move(double forward, double lateral, double turn) {

        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                lateral,
                turn,
                robot.getPose().heading()
        );
        robot.follower.manual(powers);
    }

    /**
     * Turns to the nearest flower's heading and slides onto its x line.
     * The driver still controls the approach (field y).
     */
    public void alignToFlower(double lateral) {
        Pose pose = robot.getPose();
        Pose flower = distance(pose, Constants.flowerLeft) < distance(pose, Constants.flowerRight)
                ? Constants.flowerLeft
                : Constants.flowerRight;

        double correction = clampAlign(flowerAlignKP * (flower.x() - pose.x()));
        double turn = clampAlign(flowerAlignHeadingKP
                * Angle.normalizeSigned(flower.heading() - pose.heading()));

        robot.follower.manual(ManualDrive.fieldCentric(correction, lateral, turn, pose.heading()));
    }

    private double clampAlign(double power) {
        return Math.max(-flowerAlignMaxPower, Math.min(flowerAlignMaxPower, power));
    }

    private double distance(Pose a, Pose b) {
        return Math.hypot(b.x() - a.x(), b.y() - a.y());
    }

    @Override
    public void onNewPinpointData() {
        robot.follower.update();
    }
}
