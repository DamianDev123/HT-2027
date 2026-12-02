
package org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.Solvers.Opmodes.WorkingAuto.Paths.Red3TipPaths;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Storage;

@Autonomous(name = "Red 3 Tip Auto", group = "Red")
public class Red3TipAuto extends com.seattlesolvers.solverslib.command.CommandOpMode {

    private final Robot robot = Robot.getInstance();

    private Follower follower;
    private Storage storage;
    private final Red3TipPaths paths = new Red3TipPaths();

    @Override
    public void initialize() {

        robot.init(hardwareMap, telemetry);

        follower = robot.follower;
        storage = new Storage();

        follower.setPose(paths.getStartPose());

        robot.flap.set(Storage.flapUp);

        schedule(new SequentialCommandGroup(

                // PRELOAD SHOOTING
                //new WaitUntilCommand(robot.launcher.isAtSpeed),
                new WaitCommand(200),
                storage.shootCommand(),
                new WaitCommand(2500),
                storage.stopShootingCommand(),

                // FIRST PICKUP
                storage.Intake,
                new WaitCommand(1500),
                new FollowPathCommand(follower, paths.toIntakePoint1()),
                new WaitCommand(500),
                storage.Outake,

                // FIRST SHOOTING POSITION
                new FollowPathCommand(follower, paths.toShootingPoint1()),
                new WaitCommand(1500),
                storage.shootCommand(),
                new WaitCommand(1200),
                storage.stopShootingCommand(),

                // SECOND PICKUP
                storage.actuateFlap,
                storage.Intake,
                new WaitCommand(1000),
                new FollowPathCommand(follower, paths.toIntakePoint2())
                        .withTimeout(2000),
                new WaitCommand(500),

                // SECOND SHOOTING POSITION
                new FollowPathCommand(follower, paths.toShootPoint2()),
                storage.Outake,
                new WaitCommand(2500),
                storage.shootCommand(),
                new WaitCommand(1000),
                storage.stopShootingCommand(),

                // THIRD PICKUP
                storage.actuateFlap,
                storage.Intake,
                new WaitCommand(500),
                new FollowPathCommand(follower, paths.toIntakePoint3()),
                new WaitCommand(500),

                // THIRD SHOOTING POSITION
                new FollowPathCommand(follower, paths.toShootPoint3()),
                new WaitCommand(500),
                storage.shootCommand(),
                new WaitCommand(1000),
                storage.stopShootingCommand(),

                // PARK
                new FollowPathCommand(follower, paths.toPark())

        ));
    }

    @Override
    public void run() {

        super.run();

        CommandScheduler.getInstance().run();

        robot.drivetrain.stopAligning();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );
        telemetry.addData("Storage Full", Storage.full);

        telemetry.update();

        robot.updateLoop();
    }

    @Override
    public void end() {
        robot.intakeMotor.set(0);
        robot.transferMotor.set(0);
    }
}
