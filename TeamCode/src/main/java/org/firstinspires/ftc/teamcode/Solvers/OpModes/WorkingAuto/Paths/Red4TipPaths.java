package org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto.Paths;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Red4TipPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(30.7116, 8.3142, 90);
    private final Pose toIntakePoint1 = poseFactory.of(6.6312, 11.1554, -90);
    private final Pose toIntakePoint1Control1 = poseFactory.of(28.6545, 43.1264, 0);
    private final Pose toShootingPoint1 = poseFactory.of(34.698, 125.0407, -90);
    private final Pose toShootingPoint1Control1 = poseFactory.of(20.5864, 76.2825, 0);
    private final Pose toShootingPoint1Control2 = poseFactory.of(32.2944, 37.4262, 0);
    private final Pose toIntakePoint2Start = poseFactory.of(34.698, 125.0407, -90);
    private final Pose toIntakePoint2 = poseFactory.of(10.2889, 106.5622, 180);
    private final Pose toIntakePoint2Control1 = poseFactory.of(35.4259, 105.8494, 0);
    private final Pose toShootPoint2 = poseFactory.of(52.0531, 117.9695, -164.723);
    private final Pose toIntakePoint3Start = poseFactory.of(52.0531, 117.9695, -165);
    private final Pose toIntakePoint3 = poseFactory.of(47.6132, 127.7325, 90);
    private final Pose toShootPoint3Start = poseFactory.of(47.6132, 127.7325, 90);
    private final Pose toShootPoint3 = poseFactory.of(51.3078, 117.7554, 90);
    private final Pose toPark = poseFactory.of(11.9107, 104.5497, -161.4692);

    public Path toIntakePoint1() {
        return Paths.curve(start, toIntakePoint1Control1, toIntakePoint1).constant(toIntakePoint1);
    }

    public Path toShootingPoint1() {
        return Paths.curve(toIntakePoint1, toShootingPoint1Control1, toShootingPoint1Control2, toShootingPoint1).constant(toShootingPoint1);
    }

    public Path toIntakePoint2() {
        return Paths.curve(toIntakePoint2Start, toIntakePoint2Control1, toIntakePoint2).linear(toIntakePoint2Start, toIntakePoint2);
    }

    public Path toShootPoint2() {
        return Paths.line(toIntakePoint2, toShootPoint2).reverseTangent();
    }

    public Path toIntakePoint3() {
        return Paths.line(toIntakePoint3Start, toIntakePoint3).linear(toIntakePoint3Start, toIntakePoint3);
    }

    public Path toShootPoint3() {
        return Paths.line(toShootPoint3Start, toShootPoint3).linear(toShootPoint3Start, toShootPoint3);
    }

    public Path toPark() {
        return Paths.line(toShootPoint3, toPark).tangent();
    }

    public Pose getStartPose() {
        return start;
    }

}
