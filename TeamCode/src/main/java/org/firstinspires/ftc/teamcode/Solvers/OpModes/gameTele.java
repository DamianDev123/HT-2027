package org.firstinspires.ftc.teamcode.Solvers.Opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Storage;

import java.util.function.BooleanSupplier;

@TeleOp
public class gameTele extends OpMode {
    Follower follower;
    boolean initalized = false;
    private final Robot robot = Robot.getInstance();
    Pose reset = new Pose(8.1834, 134.2157, Math.toRadians(90));
    GamepadEx gm1;
    @Override
    public void init() {
        robot.init(hardwareMap,telemetry);
        gm1 = new GamepadEx(gamepad1);
        follower = robot.follower;
    }
    public final BooleanSupplier gamepadLeftTrigger = () ->
            gm1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)<0.4;
    public final BooleanSupplier gamepadRightTrigger = () ->
            gm1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER)<0.4;

    @Override
    public void loop() {

        telemetry.addData("turretAngle",robot.turret.currentAngle);

        if(gamepad1.dpad_down) follower.setPose(reset);
        gm1.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenReleased(robot.storage.actuateFlap);

        if(gm1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)>0.4) robot.schedule(robot.storage.shootCommand(gamepadLeftTrigger));

        if(gm1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER)>0.4) robot.schedule(robot.storage.intakeCommand(gamepadRightTrigger));

        double forward = gm1.getLeftY();
        double lateral = -gm1.getLeftX();
        double turn = -gm1.getRightX();
        robot.drivetrain.move(forward,lateral,turn);
        robot.updateLoop();
    }

    @Override
    public void stop() {
        Robot.autoInitialied = false;
    }
}
