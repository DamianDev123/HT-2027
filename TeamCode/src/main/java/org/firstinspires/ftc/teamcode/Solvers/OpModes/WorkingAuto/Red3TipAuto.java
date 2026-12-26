package org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto.Paths.Red3TipPaths;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Storage;
import org.firstinspires.ftc.teamcode.helpers.FollowPathCommand;

import dev.nextftc.hardware.lynx.NextLynxModule;
import dev.nextftc.robot.opmode.BlazeBulkReadHook;
import dev.nextftc.robot.opmode.BlazeOpMode;
import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Red 3 Tip Auto", group = "Red")
public class Red3TipAuto extends BlazeOpMode {
    private final Robot robot;
    private final Red3TipPaths paths = new Red3TipPaths();
    private Follower follower;
    private boolean initialized;
    private boolean autoFinished;

    public Red3TipAuto(Robot robot) {
        super(robot, new BlazeBulkReadHook(NextLynxModule.Type.EXPANSION_HUB, false));
        this.robot = robot;
    }

    private void initializeRobot() {
        if (initialized) {
            return;
        }

        robot.init(hardwareMap, telemetry);
        follower = robot.follower;
        follower.setPose(paths.getStartPose());
        Robot.autoInitialied = true;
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

        Storage storage = robot.storage;
        Command routine = Groups.sequential(
                Commands.waitUntil(robot.launcher.isAtSpeed),
                Commands.waitMs(100),
                storage.shootCommand(),

                storage.intake(),
                Commands.waitMs(500),
                follow(paths.toIntake1(), 3000),
                follow(paths.toIntakeRetry()),
                follow(paths.toIntake1(), 500),
                Commands.waitMs(500),
                storage.stop(),

                Commands.waitMs(50),
                follow(paths.toShoot1()),
                Commands.waitMs(500),
                storage.shootCommand(),

                storage.flapDown(),
                storage.intake(),
                Commands.waitMs(500),
                follow(paths.toIntake2(), 2000),
                Commands.waitMs(50),
                storage.stop(),
                storage.shootCommand(),
                storage.flapUp(),

                storage.intake(),
                storage.flapDown(),
                follow(paths.toIntake3(), 3000),
                Commands.waitMs(500),
                storage.stop(),
                storage.flapUp(),

                Commands.waitMs(50),
                follow(paths.toShoot2()),
                Commands.waitMs(500),
                storage.shootCommand(),

                storage.intake(),
                Commands.waitMs(500),
                follow(paths.toIntake4()),
                Commands.waitMs(500),
                storage.stop(),

                Commands.waitMs(50),
                follow(paths.toShoot3()),
                Commands.waitMs(500),
                storage.shootCommand(),
                Commands.instant(this::finishAuto)
        );
        routine.schedule();
    }

    private Command follow(com.pedropathing.paths.Path path) {
        return new FollowPathCommand(follower, path).command();
    }

    private Command follow(com.pedropathing.paths.Path path, double timeoutMs) {
        return new FollowPathCommand(follower, path).withTimeout(timeoutMs);
    }

    private void finishAuto() {
        autoFinished = true;
        robot.storage.stopOutputs();
        robot.launcher.stop();
        robot.intakeMotor.setPower(0);
        robot.transferMotor.setPower(0);
    }

    @Override
    public void periodic() {
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Storage Full", Storage.full);
        telemetry.addData("Auto Finished", autoFinished);
    }

    @Override
    public void onExpansionHubBulkData() {
        robot.onNewExHubBulkData();
    }

    @Override
    public void end() {
        robot.storage.stopOutputs();
        robot.launcher.stop();
        robot.intakeMotor.setPower(0);
        robot.transferMotor.setPower(0);
        robot.launchMotor.setPower(0);
        robot.launchMotor2.setPower(0);
        Robot.autoInitialied = false;
    }
}
