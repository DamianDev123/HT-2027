
package org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Red3TipPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.7436, 7.6023, 90);
    private final Pose toIntakePoint1 = poseFactory.of(6.3768, 8.1309, -90);
    private final Pose toIntakePoint1Control1 = poseFactory.of(28.6545, 43.1264, 0);
    private final Pose toShootingPoint1Start = poseFactory.of(6.3768, 8.1309, -90);
    private final Pose toShootingPoint1 = poseFactory.of(32.6138, 130.071, 70);
    private final Pose toShootingPoint1Control1 = poseFactory.of(26.1955, 98.6083, 0);
    private final Pose toShootingPoint1Control2 = poseFactory.of(32.2944, 37.4262, 0);
    private final Pose toShootingPoint1Control3 = poseFactory.of(22.3298, 108.8489, 0);
    private final Pose toIntakePoint2Start = poseFactory.of(32.6138, 130.071, 70);
    private final Pose toIntakePoint2 = poseFactory.of(47.4117, 130.706, 90);
    private final Pose toIntakePoint2Control1 = poseFactory.of(34.095, 109.3958, 0);
    private final Pose toShootPoint2Start = poseFactory.of(47.4117, 130.706, 90);
    private final Pose toShootPoint2 = poseFactory.of(28.6994, 124.993, 70);
    private final Pose toShootPoint2Control1 = poseFactory.of(34.8961, 111.1608, 0);
    private final Pose toIntakePoint3Start = poseFactory.of(28.6994, 124.993, 70);
    private final Pose toIntakePoint3 = poseFactory.of(11.3384, 46.4353, 180);
    private final Pose toIntakePoint3Control1 = poseFactory.of(21.0718, 98.6372, 0);
    private final Pose toIntakePoint3Control2 = poseFactory.of(47.4034, 41.3394, 0);
    private final Pose toShootPoint3Start = poseFactory.of(11.3384, 46.4353, 180);
    private final Pose toShootPoint3 = poseFactory.of(46.9684, 10.5548, 90);
    private final Pose toShootPoint3Control1 = poseFactory.of(39.2601, 51.261, 0);
    private final Pose toPark = poseFactory.of(10.0045, 92.8681, 91.4354);
    private final Pose toParkControl1 = poseFactory.of(11.6364, 27.7398, 0);

    public Path toIntakePoint1() {
        return Paths.curve(start, toIntakePoint1Control1, toIntakePoint1).constant(toIntakePoint1);
    }

    public Path toShootingPoint1() {
        return Paths.curve(toShootingPoint1Start, toShootingPoint1Control1, toShootingPoint1Control2, toShootingPoint1Control3, toShootingPoint1).linear(toShootingPoint1Start, toShootingPoint1);
    }

    public Path toIntakePoint2() {
        return Paths.curve(toIntakePoint2Start, toIntakePoint2Control1, toIntakePoint2).linear(toIntakePoint2Start, toIntakePoint2);
    }

    public Path toShootPoint2() {
        return Paths.curve(toShootPoint2Start, toShootPoint2Control1, toShootPoint2).linear(toShootPoint2Start, toShootPoint2);
    }

    public Path toIntakePoint3() {
        return Paths.curve(toIntakePoint3Start, toIntakePoint3Control1, toIntakePoint3Control2, toIntakePoint3).linear(toIntakePoint3Start, toIntakePoint3);
    }

    public Path toShootPoint3() {
        return Paths.curve(toShootPoint3Start, toShootPoint3Control1, toShootPoint3).linear(toShootPoint3Start, toShootPoint3);
    }

    public Path toPark() {
        return Paths.curve(toShootPoint3, toParkControl1, toPark).tangent();
    }
    public Pose getStartPose() {
        return start;
    }

}
