package org.firstinspires.ftc.teamcode.Solvers.Opmodes;

import static org.firstinspires.ftc.teamcode.Globals.Constants.ALLIANCE_COLOR;

import org.firstinspires.ftc.teamcode.Globals.Robot;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextUtility;

@NextUtility(name = "Alliance Selector", description = "Select the alliance color with the gamepad.")
public class AllianceSelector extends NextOpMode {
    public AllianceSelector(Robot robot) {
        super(robot);
        robot.disableMechanismsForUtility();
    }

    @Override
    public void periodic() {
        if (gamepad1.cross || gamepad2.cross || gamepad1.triangle || gamepad2.triangle) {
            ALLIANCE_COLOR = "BLUE";
        } else if (gamepad1.circle || gamepad2.circle || gamepad1.square || gamepad2.square) {
            ALLIANCE_COLOR = "RED";
        }

        telemetry.addData("Cross / Triangle", "Blue");
        telemetry.addData("Circle / Square", "Red");
        telemetry.addData("Alliance Color", ALLIANCE_COLOR);
    }
}
