
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;
import org.firstinspires.ftc.teamcode.Globals.Robot;

@Configurable
public class Drivetrain extends SubsystemBase {

    private final Robot robot = Robot.getInstance();


    public void move(double forward, double lateral, double turn) {

        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                lateral,
                turn,
                robot.getPose().heading()
        );
        robot.follower.manual(powers);
    }
    @Override
    public void onNewPinpointData() {
        robot.follower.update();
    }
}
