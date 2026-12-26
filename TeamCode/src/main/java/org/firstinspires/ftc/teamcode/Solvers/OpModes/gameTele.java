package org.firstinspires.ftc.teamcode.Solvers.Opmodes;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.teamcode.Globals.Robot;

import dev.nextftc.hardware.lynx.NextLynxModule;
import dev.nextftc.robot.opmode.BlazeBulkReadHook;
import dev.nextftc.robot.opmode.BlazeOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

@NextTeleop(name = "gameTele", group = "TeleOp")
public class gameTele extends BlazeOpMode {
    private final Robot robot;
    private boolean initialized;
    private boolean previousLeftTrigger;
    private boolean previousRightTrigger;
    private boolean previousRightBumper;
    private boolean previousLeftBumper;

    private final Pose bottomLeft = new Pose(15, 134.2157, Math.toRadians(0));
    private final Pose hive = new Pose(42, 71, Math.toRadians(0));
    private final Pose topLeft = new Pose(135, 135, Math.toRadians(-90));
    private final Pose topRight = new Pose(139.5, 11.8, Math.toRadians(90));
    private final Pose flowerLeft = new Pose(62.5, 133, Math.toRadians(-90));
    private final Pose flowerRight = new Pose(111, 10.5, Math.toRadians(90));

    public gameTele(Robot robot) {
        super(robot, new BlazeBulkReadHook(NextLynxModule.Type.EXPANSION_HUB, false));
        this.robot = robot;
    }

    private void initializeRobot() {
        if (initialized) {
            return;
        }

        robot.init(hardwareMap, telemetry);
        hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint").recalibrateIMU();
        initialized = true;
    }

    @Override
    public void disabledPeriodic() {
        initializeRobot();
    }

    @Override
    public void start() {
        robot.storage.flapUp().schedule();
        robot.turret.initTurret().schedule();
    }

    @Override
    public void periodic() {
        Follower follower = robot.follower;
        if (gamepad1.dpad_down) follower.setPose(bottomLeft);
        if (gamepad1.dpad_up) follower.setPose(hive);
        if (gamepad1.dpad_left) follower.setPose(topLeft);
        if (gamepad1.dpad_right) follower.setPose(topRight);
        if (gamepad1.a) follower.setPose(flowerLeft);
        if (gamepad1.b) follower.setPose(flowerRight);

        boolean leftTrigger = gamepad1.left_trigger > 0.4;
        boolean rightTrigger = gamepad1.right_trigger > 0.4;
        boolean rightBumper = gamepad1.right_bumper;
        boolean leftBumper = gamepad1.left_bumper;

        if (leftTrigger && !previousLeftTrigger) {
            robot.storage.shootCommand(() -> gamepad1.left_trigger < 0.4).schedule();
        }
        if (rightTrigger && !previousRightTrigger) {
            robot.storage.intakeCommand(() -> gamepad1.right_trigger < 0.4).schedule();
        }
        if (rightBumper && !previousRightBumper) {
            robot.storage.outtakeCommand(() -> !gamepad1.right_bumper).schedule();
        }
        if (!leftBumper && previousLeftBumper) {
            robot.storage.actuateFlap().schedule();
        }

        previousLeftTrigger = leftTrigger;
        previousRightTrigger = rightTrigger;
        previousRightBumper = rightBumper;
        previousLeftBumper = leftBumper;

        robot.drivetrain.move(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
    }

    @Override
    public void onExpansionHubBulkData() {
        robot.onNewExHubBulkData();
    }

    @Override
    public void end() {
        Robot.autoInitialied = false;
        robot.storage.stopOutputs();
        robot.intakeMotor.setPower(0);
        robot.transferMotor.setPower(0);
        robot.launchMotor.setPower(0);
        robot.launchMotor2.setPower(0);
    }
}
