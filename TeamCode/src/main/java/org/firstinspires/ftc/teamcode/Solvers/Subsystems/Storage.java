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

    public Command Intake() {
        return instant(() -> {
            intakePower = -1;
            if (!full) {
                transferMotorPower = -1;
            }
        });
    }

    public Command Outake() {
        return instant(() -> {
            intakePower = 1;
            transferMotorPower = 1;
        });
    }

    public Command Stop() {
        return instant(() -> {
            shooting = false;
            intakePower = 0;
            transferMotorPower = 0;
        });
    }

    public Command Shoot() {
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
                Shoot(),
                Commands.waitMs(1000),
                Stop(),
                gateClose()
        );
    }

    public Command shootCommand(BooleanSupplier continueShooting) {
        return Groups.sequential(
                gateOpen(),
                Commands.waitMs(100),
                Shoot(),
                Commands.waitUntil(continueShooting),
                Stop(),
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
                Intake(),
                Commands.waitUntil(continueIntaking),
                Stop()
        );
    }

    public Command outakeCommand(BooleanSupplier continueOutaking) {
        if (shooting) {
            return instant(() -> {});
        }
        return Groups.sequential(
                Outake(),
                Commands.waitUntil(continueOutaking),
                Stop()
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
