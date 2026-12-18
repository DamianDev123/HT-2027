package org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Red3TipPaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.8581, 7.835, 180);
    private final Pose toIntake1 = poseFactory.of(10.4492, 8.5484, -90);
    private final Pose toIntake1Control1 = poseFactory.of(21.9412, 60.6062, 0);
    private final Pose toIntakeRetry = poseFactory.of(10.7912, 16.8152, -92.369);
    private final Pose toShoot1Start = poseFactory.of(10.7912, 16.8152, -90);
    private final Pose toShoot1 = poseFactory.of(38.688, 120.1212, 90);
    private final Pose toShoot1Control1 = poseFactory.of(35.235, 17.3492, 0);
    private final Pose toShoot1Control2 = poseFactory.of(12.8261, 113.3655, 0);
    private final Pose toIntake2Start = poseFactory.of(38.688, 120.1212, 90);
    private final Pose toIntake2 = poseFactory.of(47.5602, 128.9181, 90);
    private final Pose toIntake2Control1 = poseFactory.of(49.0916, 116.874, 0);
    private final Pose toIntake3Start = poseFactory.of(47.5602, 128.9181, 90);
    private final Pose toIntake3 = poseFactory.of(13.9862, 47.1083, 180);
    private final Pose toIntake3Control1 = poseFactory.of(11.3555, 72.0976, 0);
    private final Pose toIntake3Control2 = poseFactory.of(48.9945, 46.5398, 0);
    private final Pose toShoot2 = poseFactory.of(30.7476, 12.6255, 115.9234);
    private final Pose toIntake4 = poseFactory.of(8.9293, 90.6099, 84.7967);
    private final Pose toIntake4Control1 = poseFactory.of(25.4958, 58.6549, 0);
    private final Pose toIntake4Control2 = poseFactory.of(6.2823, 61.5429, 0);
    private final Pose toShoot3Start = poseFactory.of(8.9293, 90.6099, 90);
    private final Pose toShoot3 = poseFactory.of(37.5923, 10.4278, 90);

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
        return Paths.line(toShoot3Start, toShoot3).linear(toShoot3Start, toShoot3);
    }
    public Pose getStartPose() {
        return start;
    }
}
