package org.firstinspires.ftc.teamcode.Solvers.Opmodes;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Globals.Robot;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextUtility;

@NextUtility(name = "Reset Encoders", description = "Reset the turret encoder.")
public class ResetEncoders extends NextOpMode {
    public ResetEncoders(Robot robot) {
        super(robot);
        robot.disableMechanismsForUtility();
    }

    @Override
    public void start() {
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "Turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry.addLine("Turret encoder reset!");
    }
}
