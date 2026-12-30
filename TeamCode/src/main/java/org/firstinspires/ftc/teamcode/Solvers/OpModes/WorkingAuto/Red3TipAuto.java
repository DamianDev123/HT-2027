
package org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto.Paths.Red3TipPaths;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Storage;
import org.firstinspires.ftc.teamcode.helpers.FollowPathCommand;

import dev.anygeneric.blazeftc.BlazeDummyPlug;

@Autonomous(name = "Red 3 Tip Auto", group = "Red")
public class Red3TipAuto extends CommandOpMode {

    private final Robot robot = Robot.getInstance();

    private Follower follower;
    private final Red3TipPaths paths = new Red3TipPaths();

    @Override
    public void initialize() {
        robot.init(hardwareMap, telemetry);

        follower = robot.follower;
        Storage storage = robot.storage;
        follower.setPose(paths.getStartPose());
        Robot.autoInitialied = true;
        robot.storage.FlapUp().initialize();
        robot.turret.InitTurret().initialize();

        hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint").recalibrateIMU();
        schedule(new SequentialCommandGroup(

                // Wait for launcher
                new WaitUntilCommand(robot.launcher.isAtSpeed),
                new WaitCommand(100),

                // Shoot preload
                storage.shootCommand(),

                // First pickup
                storage.Intake(),
                new WaitCommand(500),
                new FollowPathCommand(follower, paths.toIntake1()).withTimeout(3000),
                new FollowPathCommand(follower, paths.toIntakeRetry()),
                new FollowPathCommand(follower, paths.toIntake1()).withTimeout(500),
                new WaitCommand(500),
                storage.Stop(),

                // First shooting position

                new WaitCommand(50),
                new FollowPathCommand(follower, paths.toShoot1()),

                new WaitCommand(500),

                // Shoot first pickup
                storage.shootCommand(),

                // Second pickup
                storage.FlapDown(),
                storage.Intake(),
                new WaitCommand(500),
                new FollowPathCommand(follower, paths.toIntake2()).withTimeout(2000),
                new WaitCommand(50),
                storage.Stop(),
                storage.shootCommand(),
                storage.FlapUp(),

                // Third pickup
                storage.Intake(),
                storage.FlapDown(),
                new FollowPathCommand(follower, paths.toIntake3()).withTimeout(3000),
                new WaitCommand(500),
                storage.Stop(),
                storage.FlapUp(),

                new WaitCommand(1400),
                // Second shooting position
                new FollowPathCommand(follower, paths.toShoot2()),
                new WaitCommand(500),

                // Shoot second pickup
                storage.shootCommand(),

                // Fourth pickup
                storage.Intake(),
                new WaitCommand(500),
                new FollowPathCommand(follower, paths.toIntake4()),
                new WaitCommand(500),
                storage.Stop(),

                // Third shooting position

                new WaitCommand(50),
                new FollowPathCommand(follower, paths.toShoot3()),
                new WaitCommand(500),

                // Shoot third pickup
                storage.shootCommand(),
                new FollowPathCommand(follower, paths.toPark()),
                new WaitCommand(50),
                new InstantCommand(this::requestOpModeStop)

        ));
    }

    @Override
    public void run() {
        super.run();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading",
                Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Storage Full", Storage.full);

        telemetry.update();

        robot.updateLoop();
    }

    @Override
    public void end() {
        robot.intakeMotor.set(0);
        robot.transferMotor.set(0);

        BlazeDummyPlug.closeBlazeFTC();
    }
}
