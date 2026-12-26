package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.StorageConstants.*;

import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;

import java.util.function.BooleanSupplier;

public class Storage extends SubsystemBase {

    private final Robot robot = Robot.getInstance();

    public static boolean full = false;
    public static double gatePos = 0.0;
    public boolean isFlapUp = true;
    private boolean shooting = false;

    public final InstantCommand Intake(){
        return new InstantCommand(() -> {
            robot.intakeMotor.set(-1);
            if(!full)
                robot.transferMotor.set(-1);
        });
    }

    public final InstantCommand Outake(){
        return new InstantCommand(() -> {
            robot.intakeMotor.set(1);
            robot.transferMotor.set(1);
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

            robot.intakeMotor.set(-1);
            robot.transferMotor.set(-transferPower);
        });
    }

    public SequentialCommandGroup shootCommand() {
        return new SequentialCommandGroup(
                GateOpen(),
                new WaitCommand(100),
                Shoot(),
                new WaitCommand(1000),
                Stop(),
                GateClose()
        );
    }

    public SequentialCommandGroup shootCommand(BooleanSupplier s) {
        shooting = true;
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
        if (shooting){
            return new SequentialCommandGroup();
        }
        return new SequentialCommandGroup(
                GateClose(),
                new WaitCommand(100),
                Intake(),
                new WaitUntilCommand(s),
                Stop()
        );
    }

    public SequentialCommandGroup OutakeCommand(BooleanSupplier s) {
        if (shooting){
            return new SequentialCommandGroup();
        }
        return new SequentialCommandGroup(
                Outake(),
                new WaitUntilCommand(s),
                Stop()
        );
    }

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
    }

    public final InstantCommand GateOpen() {
        return new InstantCommand(() -> gatePos = gateOpen);
    }

    public final InstantCommand GateClose(){
        return new InstantCommand(() -> gatePos = gateClosed);
    }

    public final ConditionalCommand actuateFlap = new ConditionalCommand(
            FlapDown(),
            FlapUp(),
            () -> isFlapUp
    );

    @Override
    public void onNewExHubBulkData() {
        robot.gate.set(gatePos);
        if (!shooting && robot.transferMotor.getCurrent(CurrentUnit.AMPS)>transferMaxCurrent) {
            full = true;
        }
        robot.telemetry.addData("F",robot.transferMotor.getCurrent(CurrentUnit.AMPS));
    }
}
