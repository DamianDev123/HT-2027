package org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Red2TipPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58, 8, 90);
    private final Pose toIntake1 = poseFactory.of(7.9554, 8.809, -90);
    private final Pose toIntake1Control1 = poseFactory.of(30.154, 40.6147, 0);
    private final Pose toIntakeRetry = poseFactory.of(8.0359, 15.7879, -90.661);
    private final Pose toShoot1Start = poseFactory.of(8.0359, 15.7879, -90);
    private final Pose toShoot1 = poseFactory.of(38.688, 120.1212, 90);
    private final Pose toShoot1Control1 = poseFactory.of(54.4089, 5.8021, 0);
    private final Pose toShoot1Control2 = poseFactory.of(19.457, 127.1144, 0);
    private final Pose toIntake2Start = poseFactory.of(38.688, 120.1212, 90);
    private final Pose toIntake2 = poseFactory.of(48.4601, 126.7751, 90);
    private final Pose toIntake2Control1 = poseFactory.of(49.0916, 116.874, 0);
    private final Pose toIntake3Start = poseFactory.of(48.4601, 126.7751, 90);
    private final Pose toIntake3 = poseFactory.of(17.684, 47.185, 180);
    private final Pose toIntake3Control1 = poseFactory.of(11.3555, 72.0976, 0);
    private final Pose toIntake3Control2 = poseFactory.of(36.745, 44.7075, 0);
    private final Pose toShoot2 = poseFactory.of(45.6917, 125.3646, -140.4922);
    private final Pose toShoot2Control1 = poseFactory.of(38.7044, 43.0427, 0);
    private final Pose toShoot2Control2 = poseFactory.of(16.8768, 101.6048, 0);
    private final Pose toPark = poseFactory.of(9.3996, 98.7053, 86.7073);
    private final Pose toParkControl1 = poseFactory.of(23.9933, 138.4991, 0);
    private final Pose toParkControl2 = poseFactory.of(46.0355, 74.709, 0);
    private final Pose toParkControl3 = poseFactory.of(6.7031, 51.8355, 0);

    public Path toIntake1() {
        return Paths.curve(start, toIntake1Control1, toIntake1).linear(start, toIntake1);
    }

    public Path toIntakeRetry() {
        return Paths.line(toIntake1, toIntakeRetry).reverseTangent();
    }

    public Path toShoot1() {
        return Paths.curve(toShoot1Start, toShoot1Control1, toShoot1Control2, toShoot1).linear(toShoot1Start, toShoot1);
    }

    public Path toIntake2() {
        return Paths.curve(toIntake2Start, toIntake2Control1, toIntake2).linear(toIntake2Start, toIntake2);
    }

    public Path toIntake3() {
        return Paths.curve(toIntake3Start, toIntake3Control1, toIntake3Control2, toIntake3).linear(toIntake3Start, toIntake3);
    }

    public Path toShoot2() {
        return Paths.curve(toIntake3, toShoot2Control1, toShoot2Control2, toShoot2).reverseTangent();
    }

    public Path toPark() {
        return Paths.curve(toShoot2, toParkControl1, toParkControl2, toParkControl3, toPark).tangent();
    }
    public Pose getStartPose() {
        return start;
    }

}
