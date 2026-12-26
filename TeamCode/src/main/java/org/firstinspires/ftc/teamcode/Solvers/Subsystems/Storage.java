package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.StorageConstants.*;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;

import java.util.function.BooleanSupplier;

public class Storage extends SubsystemBase {
    private final Robot robot = Robot.getInstance();

    public static volatile boolean full = false;
    public static volatile double gatePos = 0.0;
    public volatile boolean isFlapUp = true;
    private volatile boolean shooting = false;
    private volatile double intakePower = 0;
    private volatile double transferMotorPower = 0;

    public void resetForOpMode() {
        full = false;
        gatePos = gateClosed;
        isFlapUp = true;
        shooting = false;
        intakePower = 0;
        transferMotorPower = 0;
    }

    public Command intake() {
        return instant(() -> {
            intakePower = -1;
            if (!full) {
                transferMotorPower = -1;
            }
        });
    }

    public Command outtake() {
        return instant(() -> {
            intakePower = 1;
            transferMotorPower = 1;
        });
    }

    public Command stop() {
        return instant(this::stopOutputs);
    }

    public void stopOutputs() {
        shooting = false;
        intakePower = 0;
        transferMotorPower = 0;
    }

    public Command shoot() {
        return instant(() -> {
            shooting = true;
            full = false;
            intakePower = -1;
            transferMotorPower = -transferPower;
        });
    }

    public Command shootCommand() {
        return Groups.sequential(
                gateOpen(),
                Commands.waitMs(100),
                shoot(),
                Commands.waitMs(1000),
                stop(),
                gateClose()
        );
    }

    public Command shootCommand(BooleanSupplier continueShooting) {
        return Groups.sequential(
                gateOpen(),
                Commands.waitMs(100),
                shoot(),
                Commands.waitUntil(continueShooting),
                stop(),
                gateClose()
        );
    }

    public Command intakeCommand(BooleanSupplier continueIntaking) {
        if (shooting) {
            return instant(() -> {});
        }
        return Groups.sequential(
                gateClose(),
                Commands.waitMs(100),
                intake(),
                Commands.waitUntil(continueIntaking),
                stop()
        );
    }

    public Command outtakeCommand(BooleanSupplier continueOuttaking) {
        if (shooting) {
            return instant(() -> {});
        }
        return Groups.sequential(
                outtake(),
                Commands.waitUntil(continueOuttaking),
                stop()
        );
    }

    public Command flapDown() {
        return instant(() -> isFlapUp = false);
    }

    public Command flapUp() {
        return instant(() -> isFlapUp = true);
    }

    public Command gateOpen() {
        return instant(() -> gatePos = gateOpen);
    }

    public Command gateClose() {
        return instant(() -> gatePos = gateClosed);
    }

    public Command actuateFlap() {
        return Commands.conditional(() -> isFlapUp, flapDown(), flapUp());
    }

    @Override
    public void periodic() {
        double transferCurrent = robot.transferMotor.getCurrent(CurrentUnit.AMPS);
        if (!shooting && transferCurrent > transferMaxCurrent) {
            full = true;
        }
        robot.telemetry.addData("F", transferCurrent);
    }

    @Override
    public void onNewExHubBulkData() {
        robot.intakeMotor.setPower(intakePower);
        robot.transferMotor.setPower(transferMotorPower);
        robot.gate.setPosition(gatePos);
        robot.flap.setPosition(isFlapUp ? flapUp : flapDown);
    }
}
