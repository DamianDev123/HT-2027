
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.helpers.HelpersFunction;

import dev.nextftc.control.ControlSystem;
import dev.nextftc.control.KineticState;
import dev.nextftc.control.feedback.PIDCoefficients;

@Configurable
public class Drivetrain extends SubsystemBase {

    private final Robot robot = Robot.getInstance();

    private double forward = 0.0;
    private double lateral = 0.0;
    private double turn = 0.0;

    private boolean aligning = false;

    // ==========================================
    // ALIGNMENT PID
    // ==========================================

    public static PIDCoefficients alignPID =
            new PIDCoefficients(0.56, 0, 0.0);

    public static ControlSystem alignController =
            ControlSystem.builder()
                    .posPid(alignPID)
                    .build();

    public static double MAX_TURN_POWER = 1.0;
    ElapsedTime t = new ElapsedTime();
    public static double ALIGNMENT_TOLERANCE =
            Math.toRadians(1.5);

    // ==========================================
    // DRIVE UPDATE
    // ==========================================

    @Override
    public void periodic() {


    }

    // ==========================================
    // DRIVER CONTROL
    // ==========================================

    public void move(double forward, double lateral, double turn) {

        this.forward = forward;
        this.lateral = lateral;
        this.turn = turn;
        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                lateral,
                aligning? alignTo(): turn,
                robot.getPose().heading()
        );

        robot.telemetry.addData("ClosestAngle", HelpersFunction.getClosestPointHeading(robot.getPose()));
        robot.telemetry.addData("TargetAngle", robot.getPose().heading());
        robot.telemetry.addData("CalcPower", alignTo());
        robot.telemetry.addData("aligning", aligning);
        robot.follower.manual(powers);
    }

    // ==========================================
    // AUTOMATIC ALIGNMENT
    // ==========================================

    public double alignTo() {
        double targetHeading = -Math.toRadians(robot.turret.getHiveAngle());

        double currentHeading =
                robot.getPose().heading();

        // Calculate shortest angular error
        double error = Math.atan2(
                Math.sin(targetHeading - currentHeading),
                Math.cos(targetHeading - currentHeading)
        );

        // Initialize controller when alignment starts
        if (!aligning) {
            alignController.reset();
        }

        // Give PID a relative position target.
        // This avoids the 0/2PI angle discontinuity.
        alignController.setGoal(
                new KineticState(error, 0)
        );

        double output = alignController.calculate(
                new KineticState(0, 0)
        );

        // Clamp output
        output = Math.max(
                -MAX_TURN_POWER,
                Math.min(MAX_TURN_POWER, output)
        );

        // Stop when aligned
        if (Math.abs(error) <= ALIGNMENT_TOLERANCE) {
            output = 0;
        }

        turn = output;

        return output;
    }

    // ==========================================
    // ALIGNMENT CONTROL
    // ==========================================

    public void stopAligning() {

        aligning = false;
        turn = 0;

        alignController.reset();
    }
    public void startAligning() {

        aligning = true;
        turn = 0;

        alignController.reset();
    }

    public final InstantCommand cycleA = new InstantCommand(() -> {
        if(t.milliseconds()<200) return;
        if(aligning) stopAligning();else startAligning();
        t.reset();
    });


}
