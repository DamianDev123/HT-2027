package org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Red3TipPaths {



    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.1326, 8.8297, 90);
    private final Pose toIntake1 = poseFactory.of(7.6213, 9.1002, -90);
    private final Pose toIntake1Control1 = poseFactory.of(33.4579, 43.2836, 0);
    private final Pose toIntakeRetry = poseFactory.of(7.7577, 17.2479, -90.9588);
    private final Pose toShoot1Start = poseFactory.of(7.7577, 17.2479, -90);
    private final Pose toShoot1 = poseFactory.of(38.688, 120.1212, 90);
    private final Pose toShoot1Control1 = poseFactory.of(57.3992, 8.7886, 0);
    private final Pose toShoot1Control2 = poseFactory.of(15.8392, 132.5047, 0);
    private final Pose toIntake2Start = poseFactory.of(38.688, 120.1212, 90);
    private final Pose toIntake2 = poseFactory.of(46.8037, 126.3582, 90);
    private final Pose toIntake2Control1 = poseFactory.of(49.0916, 116.874, 0);
    private final Pose toIntake3Start = poseFactory.of(46.8037, 126.3582, 90);
    private final Pose toIntake3 = poseFactory.of(14.2486, 46.8971, 180);
    private final Pose toIntake3Control1 = poseFactory.of(11.3555, 72.0976, 0);
    private final Pose toIntake3Control2 = poseFactory.of(48.9945, 46.5398, 0);
    private final Pose toShoot2 = poseFactory.of(30.7476, 12.6255, 115.707);
    private final Pose toIntake4 = poseFactory.of(61.7499, 124.3099, 38.283);
    private final Pose toIntake4Control1 = poseFactory.of(8.4178, 136.2946, 0);
    private final Pose toIntake4Control2 = poseFactory.of(18.8752, 90.4702, 0);
    private final Pose toShoot3 = poseFactory.of(37.5923, 10.4278, 93.5536);
    private final Pose toShoot3Control1 = poseFactory.of(0, 82.1966, 0);
    private final Pose toShoot3Control2 = poseFactory.of(35.2084, 48.8159, 0);
    private final Pose toPark = poseFactory.of(9.7971, 95.8236, 122.7057);
    private final Pose toParkControl1 = poseFactory.of(36.6263, 54.042, 0);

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
        return Paths.line(toIntake3, toShoot2).reverseTangent();
    }

    public Path toIntake4() {
        return Paths.curve(toShoot2, toIntake4Control1, toIntake4Control2, toIntake4).tangent();
    }

    public Path toShoot3() {
        return Paths.curve(toIntake4, toShoot3Control1, toShoot3Control2, toShoot3).reverseTangent();
    }

    public Path toPark() {
        return Paths.curve(toShoot3, toParkControl1, toPark).tangent();
    }

    public Pose getStartPose() {
        return start;
    }
}
