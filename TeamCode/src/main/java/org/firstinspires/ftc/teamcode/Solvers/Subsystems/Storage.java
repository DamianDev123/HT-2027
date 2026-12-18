
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Globals.Robot;

import java.util.function.BooleanSupplier;

@Configurable
public class Storage extends SubsystemBase {

    private final Robot robot = Robot.getInstance();
    private final DigitalChannel transferBeam;

    public static boolean full = false;
    public static double transferMaxCurrent = 5.5;
    public static double flapDown = 0.47;
    public static double transferPower= 1;
    public static double gateClosed = 0.51;
    public static double gateOpen = 0.198;
    public static double gatePos = 0.0;

    public static double flapUp = 0.9;
    public boolean isFlapUp = true;

    private boolean shooting = false;

    // Intake
    public final InstantCommand Intake(){
        return new InstantCommand(() -> {
            robot.intakeMotor.set(-1);
            if(!full)
                robot.transferMotor.set(-1);
        });
    }

    public final InstantCommand Stop(){
        return new InstantCommand(() -> {
            shooting = false;
            robot.intakeMotor.set(0);
            robot.transferMotor.set(0);
        });
    }
    public final InstantCommand Shoot(){
        return new InstantCommand(() -> {
            shooting = true;
            full = false;

            // Run both motors simultaneously
            robot.intakeMotor.set(-1);
            robot.transferMotor.set(-transferPower);
        });
    }
    public SequentialCommandGroup shootCommand() {
        return new SequentialCommandGroup(
                GateOpen(),
                new WaitCommand(100),
                Shoot(),
                new WaitCommand(700),
                Stop(),
                GateClose()

        );
    }
    public SequentialCommandGroup shootCommand(BooleanSupplier s) {
        return new SequentialCommandGroup(
                GateOpen(),
                new WaitCommand(100),
                Shoot(),
                new WaitUntilCommand(s),
                Stop(),
                GateClose()
        );
    }
    public SequentialCommandGroup intakeCommand(BooleanSupplier s) {
        return new SequentialCommandGroup(

                GateClose(),
                new WaitCommand(100),
                Intake(),
                new WaitUntilCommand(s),
                Stop()
        );
    }



    // Flap
    public final InstantCommand FlapDown() {
        return new InstantCommand(() -> {
            robot.flap.set(flapDown);
            isFlapUp = false;
        });
    }

    public final InstantCommand FlapUp(){
        return new InstantCommand(() ->{
            robot.flap.set(flapUp);
            isFlapUp = true;
        });
    };
    public final InstantCommand GateOpen() {
        return new InstantCommand(() -> {
            gatePos = gateOpen;
        });
    }

    public final InstantCommand GateClose(){
        return new InstantCommand(() ->{
            gatePos = gateClosed;
        });
    };


    public final ConditionalCommand actuateFlap = new ConditionalCommand(
            FlapDown(),
            FlapUp(),
            () -> isFlapUp
    );



    public Storage() {
        transferBeam = robot.breakBeam1;

    }

    @Override
    public void periodic() {
        robot.gate.set(gatePos);
        if (!shooting && robot.transferMotor.getCurrent(CurrentUnit.AMPS)>transferMaxCurrent) {
            full = true;
        }
        robot.telemetry.addData("F",robot.transferMotor.getCurrent(CurrentUnit.AMPS));
    }
}
